/**
 * 内置知识库：MK-RKH01-00-00 工业机器人操作与运维工作站 (ABB IRB 120-3/0.58)
 * 同时用于：
 *  1. AI 写程序与智能纠错的 RAG 知识上下文注入（确保大模型输出真实可执行的 RAPID 程序）
 *  2. 前端“知识库 / RAPID 速查”面板展示与一键插入代码片段
 */

export interface KnowledgeSnippet {
  id: string;
  category: 'motion' | 'io' | 'control' | 'data' | 'process';
  title: string;
  syntax: string;
  description: string;
  example: string;
}

export const RAPID_SNIPPETS: KnowledgeSnippet[] = [
  {
    id: 'movej',
    category: 'motion',
    title: 'MoveJ — 关节空间快速移动',
    syntax: 'MoveJ 目标点, 速度, 转弯半径, 工具\\WObj:=工件坐标系;',
    description: '各轴独立插补，运动速度最快、不易遇到奇异点，适合大范围空移和接近安全过渡点。',
    example: 'MoveJ Offs(pBoardOrigin, 0, 0, 60), v500, z10, tool_pen\\WObj:=wobj0;',
  },
  {
    id: 'movel',
    category: 'motion',
    title: 'MoveL — 空间直线精确移动',
    syntax: 'MoveL 目标点, 速度, 转弯半径, 工具\\WObj:=工件坐标系;',
    description: 'TCP 沿严格直线运动，适合涂胶、焊接、垂直下探抓取和抬升。注意避免直线路径穿过奇异点或工作台。',
    example: 'MoveL pBoard1, v150, fine, tool_pen\\WObj:=wobj0;',
  },
  {
    id: 'movec',
    category: 'motion',
    title: 'MoveC — 空间圆弧插补',
    syntax: 'MoveC 中间点, 终点, 速度, 转弯半径, 工具\\WObj:=工件坐标系;',
    description: '以当前点为起点，经由中间点 pVia 走圆弧到达终点 pTo（三点不能共线）。',
    example: 'MoveC pArcMid, pArcEnd, v100, z1, tool_pen\\WObj:=wobj0;',
  },
  {
    id: 'moveabsj',
    category: 'motion',
    title: 'MoveAbsJ — 绝对关节角度回零/复位',
    syntax: 'MoveAbsJ 关节目标, 速度, 转弯半径, 工具;',
    description: '直接驱动 J1~J6 到指定角度，消除多解歧义和奇异姿态，常用于程序开头/结尾回安全原点 jHome。',
    example: 'MoveAbsJ jHome, v500, fine, tool0;',
  },
  {
    id: 'offs',
    category: 'data',
    title: 'Offs — 工件坐标系线性偏移函数',
    syntax: 'Offs(基准点, dx, dy, dz)',
    description: '在不修改原点位的前提下，沿工件坐标系 X/Y/Z 偏移指定毫米数。最常用于安全抬升点（dz=+60）和码垛行列计算。',
    example: 'MoveL Offs(pPalletBase, col*52, row*52, layer*28), v200, fine, tool_suction\\WObj:=wobj0;',
  },
  {
    id: 'setdo',
    category: 'io',
    title: 'SetDO / Set / Reset — 数字量输出控制',
    syntax: 'SetDO 信号名, 1;  /  SetDO 信号名, 0;',
    description: '控制末端执行器与外设状态：do_suction(真空吸盘)、do_gripper(气动夹爪)、do_glue(涂胶开关)、do_drill(电钻打磨)、do_clamp(夹紧气缸)。',
    example: 'SetDO do_suction, 1;\nWaitTime 0.4;',
  },
  {
    id: 'waittime',
    category: 'io',
    title: 'WaitTime — 工艺延时等待',
    syntax: 'WaitTime 秒数;',
    description: '在吸盘抽真空、夹爪闭合或涂胶起枪后短暂等待（通常 0.3~0.5s），确保动作到位防止掉件。',
    example: 'SetDO do_suction, 1;\nWaitTime 0.4;',
  },
  {
    id: 'forloop',
    category: 'control',
    title: 'FOR 循环 — 码垛/阵列批量作业',
    syntax: 'FOR i FROM 起始 TO 结束 DO ... ENDFOR',
    description: '配合 Offs() 实现多层、多行多列自动码垛和批量分拣。',
    example: 'FOR i FROM 0 TO 3 DO\n  MoveL Offs(pPick, 0, 0, 60), v400, z10, tool_suction\\WObj:=wobj0;\nENDFOR',
  },
  {
    id: 'proc',
    category: 'control',
    title: 'PROC 子程序模块化封装',
    syntax: 'PROC 子程序名() ... ENDPROC',
    description: '将初始化、取料、放料、涂胶轨迹拆分为独立例行程序，由 main() 顺序调用。',
    example: 'PROC GoHome()\n  MoveAbsJ jHome, v500, fine, tool0;\nENDPROC',
  },
];

export interface DynamicWorkstationKnowledge {
  robotModel: string;
  workstationModel: string;
  boardCenter: [number, number, number];
  boardArrayOrigin: [number, number, number];
  tcpNeedleTip: [number, number, number];
  palletPickPos: [number, number, number];
  chuteDropPos: [number, number, number];
  palletPlaceOrigin: [number, number, number];
  cylinderPickOrigin: [number, number, number];
  toolRackSlots: {
    gripper: [number, number, number];
    suction: [number, number, number];
    glue_pen: [number, number, number];
    drill: [number, number, number];
  };
  tableSurfaceZ: number;
  tools: Array<{ name: string; desc: string; tcpOffset: [number, number, number] }>;
  signals: Array<{ name: string; desc: string }>;
}

export function buildKnowledgeBasePrompt(kb: DynamicWorkstationKnowledge): string {
  const [bx, by, bz] = kb.boardCenter;
  const [bax, bay, baz] = kb.boardArrayOrigin;
  const [nx, ny, nz] = kb.tcpNeedleTip;
  const [pkx, pky, pkz] = kb.palletPickPos;
  const [cdx, cdy, cdz] = kb.chuteDropPos;
  const [plx, ply, plz] = kb.palletPlaceOrigin;
  const [cylx, cyly, cylz] = kb.cylinderPickOrigin;

  return `
# 工作站与 ABB IRB 120 知识库（MK-RKH01-00-00 工业机器人操作与运维工作站）

## 1. 机器人硬件参数
- 型号：${kb.robotModel}（6轴工业机器人，负载 3kg，臂展 580mm）
- 关节限位（度）：J1 [-165, 165], J2 [-110, 110], J3 [-110, 70], J4 [-160, 160], J5 [-120, 120], J6 [-400, 400]
- 坐标系约定（基坐标系 wobj0，单位 mm）：+X 指向工作站前方，+Y 指向机器人左侧，+Z 竖直向上，原点位于机器人底座安装面中心。
- 末端垂直向下姿态四元数（ABB [q1, q2, q3, q4]）：[0, 0, 1, 0]（或等价 [0, 1, 0, 0]）。
- 桌面安全高度：Z 不得低于 ${kb.tableSurfaceZ.toFixed(0)} mm（否则发生碰撞报警）。

## 2. 已标定的工具坐标系（tooldata，无需重新定义可直接使用）
${kb.tools.map((t) => `- ${t.name}：${t.desc}，TCP 偏移 [${t.tcpOffset.join(', ')}] mm`).join('\n')}
- tool0：机械臂原始 6 轴法兰中心 [0, 0, 0]

## 3. 工作站真实工位标定坐标（基坐标系 wobj0，单位 mm，已与 3D 模型对齐）
- 预设安全原点关节角：CONST jointtarget jHome := [[0, 0, 0, 0, 90, 0], [9E9,9E9,9E9,9E9,9E9,9E9]];
- **涂胶/编程学习板（RKH01-03-01）真实全尺寸板面**：基准中心 [${bx.toFixed(1)}, ${by.toFixed(1)}, ${bz.toFixed(1)}]，**整块铝板实际范围 X∈[-175.5, 74.5] mm、Y∈[234.9, 634.9] mm（400×250 mm）**，表面高度 Z=${bz.toFixed(1)} mm，安全抬笔高度 Z=${(bz + 45).toFixed(1)} mm。学生在板面任意位置（包括 Y=420~630 mm 区域）画笔圈注或点选均属于有效学习板区域，**不要误判为超出学习板或不能直接用**；若确实需要精确对位或测量工具，直接操控/生成机器人末端工具探针点位进行标定验证。
- **涂胶学习板左侧矩形阵列区（FOR 循环排列练习）**：2×2 首件位约 [${bax.toFixed(1)}, ${bay.toFixed(1)}, ${baz.toFixed(1)}]，行沿 +X 间距 40 mm，列沿 +Y 间距 42 mm。
- **气缸送料滑台（RKH01-05，H 形工件料仓）**：必须先开启 \`SetDO do_cylinder, 1; WaitTime 0.6;\` 将滑台向左送出 230 mm 至可达区！料仓共 6 件 H 形工件，但仅前 5 件可达（i=0..4，沿 +X 每隔 50 mm，首件 [${cylx.toFixed(1)}, ${cyly.toFixed(1)}, ${cylz.toFixed(1)}]；第 6 件 X=${(cylx + 250).toFixed(1)} 距腕心 594.7mm 超出 580mm 臂展）。推荐用 \`tool_gripper\` 配合 \`do_gripper\` 夹取。
- **工件精确尺寸（用于叠放层高计算）**：
  - H 形工件（\`H_1..H_6\`）：外形 31.6×31.6 mm，**实际单件高 12.6 mm**（在学习板表面 Z=${bz.toFixed(1)} mm 竖直堆叠时，第 k 层（k=0..4）工件中心 Z = ${(bz + 6.3).toFixed(1)} + k×12.6，对应夹爪 TCP 目标 Z = ${(bz + 14.3).toFixed(1)} + k×12.6，因为夹爪 TCP 在工件中心上方 8mm）。
  - 码垛方形工件（\`box\`）：32×32×18 mm；圆形工件（\`cylinder\`）：Ø34×18 mm，**码垛层高 18.0 mm**。
  - 仿真器已支持工件叠放支撑与重力落位（释放后会落到学习板/码垛台或下方工件顶面）。
- **真实快换工具架对接位（RKH01-02，用裸法兰 \`tool0\` 对接，\`SetDO do_tool_lock, 1\` 锁紧取下，\`SetDO do_tool_lock, 0\` 解锁放回）**：
  - 1 号位 气动夹爪 \`tool_gripper\`：[${kb.toolRackSlots.gripper.map((n) => n.toFixed(1)).join(', ')}]（RKH01-02-03 双指夹爪）
  - 2 号位 涂胶描图笔 \`tool_pen\`：[${kb.toolRackSlots.glue_pen.map((n) => n.toFixed(1)).join(', ')}]（RKH01-02-02 直筒尖嘴笔，TCP 对针专用）
  - 3 号位 真空吸盘 \`tool_suction\`：[${kb.toolRackSlots.suction.map((n) => n.toFixed(1)).join(', ')}]（波纹硅胶吸盘，TCP [0, 0, 178.1] mm）
  - 4 号位（已清空归档，当前为空位）
  - 前方独立支架 电钻工具 \`tool_drill\`：[${kb.toolRackSlots.drill.map((n) => n.toFixed(1)).join(', ')}]（主轴滚花夹头钻头，TCP [-41.1, 0, 211.1] mm）
  - **重要 L 型防撞快换路径（1/2/3 号后排挂架）**：工具底部两根锥形定位销插入挂板定位孔（深 **8.3 mm**），下法兰距挂板底面余隙仅 **13.9~14.7 mm**！因此**取下时**必须先 \`MoveL Offs(pRack, 0, 0, 11)\` 微抬 **11 mm** 拔出定位销（切忌抬太高！），再 \`MoveL Offs(pRack, 75, 0, 11)\` 沿 +X 退出 U 型叉口，最后 \`MoveL Offs(pRack, 75, 0, 55)\` 抬升离开；**归还时**严格逆序（\`Offs(75,0,55)\` → \`Offs(75,0,11)\` → \`Offs(0,0,11)\` → \`pRack\` → 解锁 → \`Offs(0,0,55)\`）！
  - 注：挂架对接坐标 \`toolRackSlots\` 已含主盘精确贴合面 **+36.7 mm** 偏移（后排统一 \`X=-304.7 mm, Z=283.6 mm\`，前方电钻 \`Z=241.6 mm\`），主盘底面与工具盘顶面严密贴合无穿模！
- **TCP 标定下针尖端（RKH01-03-02）**：约 [${nx.toFixed(1)}, ${ny.toFixed(1)}, ${nz.toFixed(1)}]。
- **码垛滑道取料位（RKH01-04-07）**：约 [${pkx.toFixed(1)}, ${pky.toFixed(1)}, ${pkz.toFixed(1)}]，取料上方安全过渡点建议用 Offs(pPick, 0, 0, 65)。
- **码垛滑道上端投放位（RKH01-04-07）**：约 [${cdx.toFixed(1)}, ${cdy.toFixed(1)}, ${cdz.toFixed(1)}]，夹爪松开工件后工件会自动沿滑道斜坡滑落排队。
- **码垛台放置基准位（RKH01-04-03）**：首件位约 [${plx.toFixed(1)}, ${ply.toFixed(1)}, ${plz.toFixed(1)}]，工件间距建议 X/Y 方向 46~52 mm，层高 Z 约 26 mm，放料上方过渡点建议 Offs(..., 0, 0, 65)。

## 4. 数字量 I/O 信号表
${kb.signals.map((s) => `- ${s.name}：${s.desc}`).join('\n')}

## 5. 本平台支持的 ABB RAPID 标准语法规范（写程序必须严格遵守！）
1. 模块结构：
   MODULE MainModule
     CONST jointtarget jHome := [[0,0,0,0,90,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
     CONST robtarget p1 := [[x,y,z],[0,0,1,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
     PROC main()
       ...
     ENDPROC
   ENDMODULE
2. 注释用叹号 "!"，每条语句必须以英文分号 ";" 结尾，赋值必须用 ":="。
3. 运动指令：
   - MoveAbsJ jHome, v500, fine, tool0;
   - MoveJ pTarget, v500, z10, tool_pen\\WObj:=wobj0;
   - MoveL pTarget, v150, fine, tool_pen\\WObj:=wobj0;
   - MoveC pVia, pTo, v100, z1, tool_pen\\WObj:=wobj0;
   - 支持 Offs(pBase, dx, dy, dz) 与 RelTool(pBase, dx, dy, dz)。
4. I/O 与流程：SetDO do_suction, 1; / Set do_glue; / Reset do_glue; / WaitTime 0.4; / TPWrite "消息"; / FOR i FROM 0 TO 3 DO ... ENDFOR / IF ... THEN ... ENDIF / 自定义 PROC 子程序。
5. 工艺安全铁律：
   - 抓取/放置、涂胶落笔/抬笔前后，必须先通过 Offs(p, 0, 0, 50~70) 到达上方过渡点，再 MoveL 垂直下探，避免斜向碰撞！
   - 使用气动夹爪 (tool_gripper) 抓取气缸滑台 H 形工件时，姿态四元数应旋转 90° 使用 [0, 0.7071, 0.7071, 0]；**在左侧斜滑道取料 (pPick) 或投放 (pChuteDrop)** 时（无论吸盘还是夹爪），必须使用贴合 32.1° 斜坡法向的倾角四元数 **[0.1954, 0.6796, 0.6796, -0.1954]**！
   - 对接后排快换工具架 (1/2/3 号位) 时，姿态四元数应旋转 180° 使用 [0, 1, 0, 0]，确保快换主盘与工具盘的黄色电接点模块同向严密对插！
   - 吸盘/夹爪开合（SetDO do_suction, 1 或 0）后，建议紧跟 WaitTime 0.3~0.5 确保建立真空/释放完成！
   - 涂胶描图只在接触学习板轨迹段开启 do_glue，空移前务必关闭 do_glue！
`.trim();
}
