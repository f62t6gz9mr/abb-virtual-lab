export type AnnotationTool = 'select' | 'region' | 'draw' | 'erase';

export interface RaycastHitInfo {
  partName: string;
  meshName: string;
  robotPosMm: [number, number, number];
}

export interface AnnotationSubmitPayload {
  tool: Exclude<AnnotationTool, 'erase'>;
  comment: string;
  partName: string;
  meshName: string;
  robotPosMm: [number, number, number];
  regionCornersMm?: Array<[number, number, number]>;
  screenshotDataUrl: string;
}

export interface SceneAnnotatorHost {
  container: HTMLElement;
  raycastClientPoint: (clientX: number, clientY: number) => RaycastHitInfo | null;
  captureBaseFrame: (targetCanvas: HTMLCanvasElement) => void;
  onAttach: (payload: AnnotationSubmitPayload) => void;
  onStateChange?: (active: boolean) => void;
}

interface Stroke {
  points: Array<{ x: number; y: number }>;
}

interface RegionBox {
  x: number;
  y: number;
  w: number;
  h: number;
}

interface PointPin {
  x: number;
  y: number;
  hit: RaycastHitInfo | null;
}

/**
 * Interactive 3D Viewport Visual Annotation Overlay:
 * Supports Select (点选), Region (框选), Draw (画笔), and Erase (橡皮擦)
 * with a floating inline comment popover ("沿着这个方形转一圈" + Attach).
 */
export class SceneAnnotator {
  private host: SceneAnnotatorHost;
  private active = false;
  private tool: AnnotationTool = 'select';

  private overlayEl: HTMLDivElement;
  private canvas: HTMLCanvasElement;
  private ctx: CanvasRenderingContext2D;
  private toolbarEl: HTMLDivElement;
  private popoverEl: HTMLDivElement;
  private popoverInput: HTMLInputElement;
  private popoverIconEl: HTMLElement;
  private popoverMetaEl: HTMLElement;
  private hoverTipEl: HTMLDivElement;

  // Active annotation geometry in CSS pixels relative to container
  private pointPin: PointPin | null = null;
  private regionBox: RegionBox | null = null;
  private strokes: Stroke[] = [];
  private activeStroke: Stroke | null = null;
  private dragStart: { x: number; y: number } | null = null;
  private isDragging = false;
  private lastAnchor: { x: number; y: number } | null = null;

  constructor(host: SceneAnnotatorHost) {
    this.host = host;

    this.overlayEl = document.createElement('div');
    this.overlayEl.className = 'annot-overlay';

    this.canvas = document.createElement('canvas');
    this.canvas.className = 'annot-canvas';
    this.ctx = this.canvas.getContext('2d')!;
    this.overlayEl.appendChild(this.canvas);

    this.hoverTipEl = document.createElement('div');
    this.hoverTipEl.className = 'annot-hover-tip';
    this.overlayEl.appendChild(this.hoverTipEl);

    // Floating top-center pill toolbar (Select | Region | Draw | Erase | Close)
    this.toolbarEl = document.createElement('div');
    this.toolbarEl.className = 'annot-toolbar';
    this.toolbarEl.innerHTML = `
      <button type="button" class="annot-tool-btn active" data-atool="select" title="点选 3D 部件">点选</button>
      <button type="button" class="annot-tool-btn" data-atool="region" title="框选 3D 区域">框选</button>
      <button type="button" class="annot-tool-btn" data-atool="draw" title="自由画笔圈注">画笔</button>
      <button type="button" class="annot-tool-btn" data-atool="erase" title="擦除标注">橡皮</button>
      <span class="annot-toolbar-sep"></span>
      <button type="button" class="annot-close-btn" title="退出标注 (ESC)">✕</button>
    `;
    this.overlayEl.appendChild(this.toolbarEl);

    // Floating inline comment popover (matching reference screenshot!)
    this.popoverEl = document.createElement('div');
    this.popoverEl.className = 'annot-popover';
    this.popoverEl.innerHTML = `
      <div class="annot-popover-row">
        <span class="annot-popover-badge" id="annot-pop-icon">
          <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M4 4l7 17 2.5-6.5L20 12 4 4z"/></svg>
        </span>
        <input type="text" class="annot-popover-input" placeholder="输入说明，例如：沿着这个方形转一圈..." />
        <button type="button" class="annot-attach-btn">附加</button>
      </div>
      <div class="annot-popover-meta"></div>
    `;
    this.popoverInput = this.popoverEl.querySelector('.annot-popover-input') as HTMLInputElement;
    this.popoverIconEl = this.popoverEl.querySelector('#annot-pop-icon') as HTMLElement;
    this.popoverMetaEl = this.popoverEl.querySelector('.annot-popover-meta') as HTMLElement;
    this.overlayEl.appendChild(this.popoverEl);

    host.container.appendChild(this.overlayEl);

    this.bindEvents();
    const ro = new ResizeObserver(() => this.syncCanvasSize());
    ro.observe(host.container);
    this.syncCanvasSize();
  }

  public isActive(): boolean {
    return this.active;
  }

  public open(initialTool: AnnotationTool = 'select') {
    this.active = true;
    this.clearGeometry();
    this.setTool(initialTool);
    this.syncCanvasSize();
    this.overlayEl.classList.add('open');
    this.host.onStateChange?.(true);
  }

  public close() {
    if (!this.active) return;
    this.active = false;
    this.clearGeometry();
    this.overlayEl.classList.remove('open');
    this.popoverEl.classList.remove('visible');
    this.hoverTipEl.style.display = 'none';
    this.host.onStateChange?.(false);
  }

  public toggle(initialTool: AnnotationTool = 'select') {
    if (this.active) this.close();
    else this.open(initialTool);
  }

  private setTool(tool: AnnotationTool) {
    this.tool = tool;
    this.toolbarEl.querySelectorAll<HTMLButtonElement>('[data-atool]').forEach((b) => {
      b.classList.toggle('active', b.dataset.atool === tool);
    });
    this.canvas.dataset.tool = tool;
    if (tool !== 'select') {
      this.hoverTipEl.style.display = 'none';
    }
  }

  private clearGeometry() {
    this.pointPin = null;
    this.regionBox = null;
    this.strokes = [];
    this.activeStroke = null;
    this.isDragging = false;
    this.dragStart = null;
    this.lastAnchor = null;
    this.popoverInput.value = '';
    this.popoverEl.classList.remove('visible');
    this.redraw();
  }

  private syncCanvasSize() {
    const rect = this.host.container.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(1, Math.round(rect.width));
    const h = Math.max(1, Math.round(rect.height));
    if (this.canvas.width !== Math.round(w * dpr) || this.canvas.height !== Math.round(h * dpr)) {
      this.canvas.width = Math.round(w * dpr);
      this.canvas.height = Math.round(h * dpr);
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      this.redraw();
    }
  }

  private bindEvents() {
    this.toolbarEl.querySelectorAll<HTMLButtonElement>('[data-atool]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const nextTool = btn.dataset.atool as AnnotationTool;
        if (nextTool === 'erase') {
          this.setTool('erase');
        } else {
          this.setTool(nextTool);
        }
      });
    });

    this.toolbarEl.querySelector('.annot-close-btn')!.addEventListener('click', (e) => {
      e.stopPropagation();
      this.close();
    });

    this.popoverEl.querySelector('.annot-attach-btn')!.addEventListener('click', (e) => {
      e.stopPropagation();
      this.submitAnnotation();
    });

    this.popoverInput.addEventListener('keydown', (e) => {
      if (e.isComposing || e.keyCode === 229) return;
      if (e.key === 'Enter') {
        e.preventDefault();
        this.submitAnnotation();
      } else if (e.key === 'Escape') {
        e.preventDefault();
        this.close();
      }
    });

    this.canvas.addEventListener('pointerdown', (e) => {
      if (!this.active || e.button !== 0) return;
      const rect = this.canvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      this.canvas.setPointerCapture(e.pointerId);

      if (this.tool === 'select') {
        const hit = this.host.raycastClientPoint(e.clientX, e.clientY);
        this.regionBox = null;
        this.strokes = [];
        this.pointPin = { x, y, hit };
        this.lastAnchor = { x, y };
        this.redraw();
        this.showPopoverAt(x + 18, y - 16, 'select', hit);
        return;
      }

      if (this.tool === 'region') {
        this.pointPin = null;
        this.strokes = [];
        this.isDragging = true;
        this.dragStart = { x, y };
        this.regionBox = { x, y, w: 0, h: 0 };
        this.popoverEl.classList.remove('visible');
        this.redraw();
        return;
      }

      if (this.tool === 'draw') {
        this.pointPin = null;
        this.regionBox = null;
        this.isDragging = true;
        this.activeStroke = { points: [{ x, y }] };
        this.strokes.push(this.activeStroke);
        this.popoverEl.classList.remove('visible');
        this.redraw();
        return;
      }

      if (this.tool === 'erase') {
        this.isDragging = true;
        this.eraseNear(x, y);
      }
    });

    this.canvas.addEventListener('pointermove', (e) => {
      if (!this.active) return;
      const rect = this.canvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;

      if (this.tool === 'select' && !this.isDragging) {
        const hit = this.host.raycastClientPoint(e.clientX, e.clientY);
        if (hit) {
          this.hoverTipEl.style.display = 'block';
          this.hoverTipEl.style.left = `${Math.min(rect.width - 210, x + 14)}px`;
          this.hoverTipEl.style.top = `${Math.max(54, y - 14)}px`;
          this.hoverTipEl.innerHTML = `<div class="annot-ht-name">${hit.partName}</div><div class="annot-ht-coord">[${hit.robotPosMm.join(', ')}] mm</div>`;
        } else {
          this.hoverTipEl.style.display = 'none';
        }
        return;
      }

      if (!this.isDragging) return;

      if (this.tool === 'region' && this.dragStart) {
        const rx = Math.min(this.dragStart.x, x);
        const ry = Math.min(this.dragStart.y, y);
        const rw = Math.abs(x - this.dragStart.x);
        const rh = Math.abs(y - this.dragStart.y);
        this.regionBox = { x: rx, y: ry, w: rw, h: rh };
        this.redraw();
      } else if (this.tool === 'draw' && this.activeStroke) {
        const last = this.activeStroke.points[this.activeStroke.points.length - 1];
        if (!last || Math.hypot(x - last.x, y - last.y) >= 3) {
          this.activeStroke.points.push({ x, y });
          this.redraw();
        }
      } else if (this.tool === 'erase') {
        this.eraseNear(x, y);
      }
    });

    this.canvas.addEventListener('pointerup', (e) => {
      if (!this.active || !this.isDragging) return;
      this.isDragging = false;
      const rect = this.canvas.getBoundingClientRect();

      if (this.tool === 'region' && this.regionBox) {
        if (this.regionBox.w < 10 && this.regionBox.h < 10) {
          // Tiny click -> treat as Select
          const x = e.clientX - rect.left;
          const y = e.clientY - rect.top;
          const hit = this.host.raycastClientPoint(e.clientX, e.clientY);
          this.regionBox = null;
          this.pointPin = { x, y, hit };
          this.redraw();
          this.showPopoverAt(x + 18, y - 16, 'select', hit);
          return;
        }
        const cx = rect.left + this.regionBox.x + this.regionBox.w / 2;
        const cy = rect.top + this.regionBox.y + this.regionBox.h / 2;
        const centerHit = this.host.raycastClientPoint(cx, cy);
        this.lastAnchor = {
          x: this.regionBox.x + this.regionBox.w + 14,
          y: this.regionBox.y + 8,
        };
        this.showPopoverAt(this.lastAnchor.x, this.lastAnchor.y, 'region', centerHit);
      } else if (this.tool === 'draw' && this.strokes.length > 0) {
        this.activeStroke = null;
        const bounds = this.getStrokesBounds();
        if (bounds) {
          const cx = rect.left + (bounds.minX + bounds.maxX) / 2;
          const cy = rect.top + (bounds.minY + bounds.maxY) / 2;
          const centerHit = this.host.raycastClientPoint(cx, cy);
          this.lastAnchor = { x: bounds.maxX + 14, y: bounds.minY };
          this.showPopoverAt(this.lastAnchor.x, this.lastAnchor.y, 'draw', centerHit);
        }
      }
    });

    window.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && this.active) {
        this.close();
      }
    });
  }

  private eraseNear(x: number, y: number) {
    let changed = false;
    if (this.pointPin && Math.hypot(this.pointPin.x - x, this.pointPin.y - y) < 28) {
      this.pointPin = null;
      changed = true;
    }
    if (
      this.regionBox &&
      x >= this.regionBox.x - 14 &&
      x <= this.regionBox.x + this.regionBox.w + 14 &&
      y >= this.regionBox.y - 14 &&
      y <= this.regionBox.y + this.regionBox.h + 14
    ) {
      this.regionBox = null;
      changed = true;
    }
    const before = this.strokes.length;
    this.strokes = this.strokes.filter(
      (s) => !s.points.some((p) => Math.hypot(p.x - x, p.y - y) < 20)
    );
    if (this.strokes.length !== before) changed = true;

    if (changed) {
      if (!this.pointPin && !this.regionBox && this.strokes.length === 0) {
        this.popoverEl.classList.remove('visible');
      }
      this.redraw();
    }
  }

  private getStrokesBounds(): { minX: number; minY: number; maxX: number; maxY: number } | null {
    let minX = Infinity,
      minY = Infinity,
      maxX = -Infinity,
      maxY = -Infinity;
    for (const s of this.strokes) {
      for (const p of s.points) {
        if (p.x < minX) minX = p.x;
        if (p.y < minY) minY = p.y;
        if (p.x > maxX) maxX = p.x;
        if (p.y > maxY) maxY = p.y;
      }
    }
    return Number.isFinite(minX) ? { minX, minY, maxX, maxY } : null;
  }

  private showPopoverAt(
    x: number,
    y: number,
    mode: 'select' | 'region' | 'draw',
    hit: RaycastHitInfo | null
  ) {
    const rect = this.host.container.getBoundingClientRect();
    const popW = 350;
    const popH = 74;

    // Position neatly next to selection without clipping outside container
    let left = x;
    if (left + popW > rect.width - 12) {
      left = Math.max(12, x - popW - 28);
    }
    left = Math.max(12, Math.min(rect.width - popW - 12, left));
    const top = Math.max(58, Math.min(rect.height - popH - 12, y));

    this.popoverEl.style.left = `${left}px`;
    this.popoverEl.style.top = `${top}px`;

    const iconMap: Record<'select' | 'region' | 'draw', string> = {
      select:
        '<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M4 4l7 17 2.5-6.5L20 12 4 4z"/></svg>',
      region:
        '<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><rect x="3" y="3" width="18" height="18" rx="2" stroke-dasharray="4 2"/></svg>',
      draw:
        '<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 19l7-7 3 3-7 7-3-3z"/><path d="M18 13l-1.5-7.5L2 2l3.5 14.5L13 18l5-5z"/></svg>',
    };
    this.popoverIconEl.innerHTML = iconMap[mode];

    const modeLabel = mode === 'select' ? '点选' : mode === 'region' ? '框选区域' : '画笔标注';
    this.popoverMetaEl.textContent = hit
      ? `${modeLabel} · ${hit.partName} · [${hit.robotPosMm.join(', ')}] mm`
      : `${modeLabel} · 工作站 3D 视图（按 Enter 附加给 AI）`;

    this.popoverEl.classList.add('visible');
    requestAnimationFrame(() => this.popoverInput.focus());
  }

  private redraw() {
    const rect = this.host.container.getBoundingClientRect();
    this.ctx.clearRect(0, 0, rect.width, rect.height);
    this.drawShapesOnContext(this.ctx, 1, 1);
  }

  private drawShapesOnContext(ctx: CanvasRenderingContext2D, sx: number, sy: number) {
    ctx.save();
    const strokeColor = '#db2777';

    // 1. Point pin
    if (this.pointPin) {
      const px = this.pointPin.x * sx;
      const py = this.pointPin.y * sy;
      ctx.beginPath();
      ctx.arc(px, py, 14 * sx, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(219, 39, 119, 0.14)';
      ctx.fill();
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 2.5 * sx;
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(px, py, 3.8 * sx, 0, Math.PI * 2);
      ctx.fillStyle = strokeColor;
      ctx.fill();
    }

    // 2. Region box (clean crisp rectangle like reference!)
    if (this.regionBox && (this.regionBox.w > 2 || this.regionBox.h > 2)) {
      const rx = this.regionBox.x * sx;
      const ry = this.regionBox.y * sy;
      const rw = this.regionBox.w * sx;
      const rh = this.regionBox.h * sy;

      ctx.fillStyle = 'rgba(219, 39, 119, 0.08)';
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 2.4 * sx;
      ctx.beginPath();
      ctx.roundRect(rx, ry, rw, rh, 4 * sx);
      ctx.fill();
      ctx.stroke();
    }

    // 3. Freehand strokes
    if (this.strokes.length > 0) {
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 3 * sx;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      for (const s of this.strokes) {
        if (s.points.length < 2) continue;
        ctx.beginPath();
        ctx.moveTo(s.points[0].x * sx, s.points[0].y * sy);
        for (let i = 1; i < s.points.length; i++) {
          ctx.lineTo(s.points[i].x * sx, s.points[i].y * sy);
        }
        ctx.stroke();
      }
    }

    ctx.restore();
  }

  private submitAnnotation() {
    const rect = this.host.container.getBoundingClientRect();
    const comment = this.popoverInput.value.trim();

    let toolUsed: Exclude<AnnotationTool, 'erase'> = 'select';
    let centerHit: RaycastHitInfo | null = null;
    let regionCornersMm: Array<[number, number, number]> | undefined;

    if (this.regionBox) {
      toolUsed = 'region';
      const cx = rect.left + this.regionBox.x + this.regionBox.w / 2;
      const cy = rect.top + this.regionBox.y + this.regionBox.h / 2;
      centerHit = this.host.raycastClientPoint(cx, cy);

      // Raycast the 4 corners of the dragged region so AI knows exact geometry dimensions in mm!
      const cornerPts = [
        [rect.left + this.regionBox.x, rect.top + this.regionBox.y],
        [rect.left + this.regionBox.x + this.regionBox.w, rect.top + this.regionBox.y],
        [rect.left + this.regionBox.x + this.regionBox.w, rect.top + this.regionBox.y + this.regionBox.h],
        [rect.left + this.regionBox.x, rect.top + this.regionBox.y + this.regionBox.h],
      ];
      const corners: Array<[number, number, number]> = [];
      for (const [qx, qy] of cornerPts) {
        const h = this.host.raycastClientPoint(qx, qy);
        if (h) corners.push(h.robotPosMm);
      }
      if (corners.length >= 2) regionCornersMm = corners;
    } else if (this.strokes.length > 0) {
      toolUsed = 'draw';
      const bounds = this.getStrokesBounds();
      if (bounds) {
        centerHit = this.host.raycastClientPoint(
          rect.left + (bounds.minX + bounds.maxX) / 2,
          rect.top + (bounds.minY + bounds.maxY) / 2
        );
      }
    } else if (this.pointPin) {
      toolUsed = 'select';
      centerHit = this.pointPin.hit;
    }

    // Composite clean 3D WebGL frame + drawn annotation overlay into a 960px JPEG
    const outCanvas = document.createElement('canvas');
    this.host.captureBaseFrame(outCanvas);
    const outCtx = outCanvas.getContext('2d')!;
    const sx = outCanvas.width / Math.max(1, rect.width);
    const sy = outCanvas.height / Math.max(1, rect.height);
    this.drawShapesOnContext(outCtx, sx, sy);

    const screenshotDataUrl = outCanvas.toDataURL('image/jpeg', 0.88);
    const partName = centerHit ? centerHit.partName : 'MK-RKH01 3D 标注区域';
    const meshName = centerHit ? centerHit.meshName : 'scene';
    const robotPosMm: [number, number, number] = centerHit ? centerHit.robotPosMm : [0, 0, 0];

    this.close();
    this.host.onAttach({
      tool: toolUsed,
      comment,
      partName,
      meshName,
      robotPosMm,
      regionCornersMm,
      screenshotDataUrl,
    });
  }
}
