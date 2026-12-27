# ABB IRB 120 虚拟仿真实验平台

基于真实 CAD 模型（ABB IRB 120-3/0.58 工业机器人操作与运维工作站）构建的**纯浏览器端**虚拟仿真教学平台：内置 6 轴正/逆运动学引擎、ABB RAPID 子集解释器、拟真 IRC5 FlexPendant 示教器与 OpenAI 兼容 AI 助教，无需安装任何工业软件，打开网页即可做机器人实训。支持一键打包为单个离线 HTML 文件，双击即用。

## 预览

| 工作站总览 | 拟真示教器 | AI 模型与外观设置 |
| --- | --- | --- |
| ![工作站总览](docs/screenshots/01-workstation.png) | ![拟真示教器](docs/screenshots/02-flexpendant.png) | ![设置](docs/screenshots/03-settings.png) |

## 特性

- **真实工作站模型**：工作站 CAD 经 STEP → GLB 管线转换、精简与压缩（`src/assets/workstation.glb`，约 16 MB），Three.js 实时渲染，含 6 轴骨架绑定、4 套快换工具、实时胶路与 3D 报警信标。
- **精确运动学**：IRB 120-3/0.58 解析正/逆运动学、6 轴限位与奇异点判定（`src/robotics/irb120.ts`）。
- **RAPID 子集**：词法/语法/语义解析器 + 解释器，精确行号报错（`src/rapid/`）；支持 `MoveJ` / `MoveL` / `MoveC` / `MoveAbsJ` 轨迹插补、碰撞与工艺逻辑检测、工件抓放状态机（`src/robotics/simulator.ts`）。
- **拟真示教器**：IRC5 FlexPendant 风格面板——急停、使能、摇杆、单轴/线性点动、示教取点、I/O 强制、事件日志（`src/ui/flexpendant.ts`）。
- **实训体系**：3 套标准实训实验 + 3 套典型故障排错实训，带实验考核判定（`src/tasks/experiments.ts`）。
- **AI 助教**：工作站标定坐标知识库（RAG 注入）+ OpenAI 兼容流式对话，支持苏格拉底/直答两种教学模式（`src/ai/`）。
- **3D 标注**：点选/框选/画笔标注，自动截图识别坐标发给 AI（`src/viewer/annotator.ts`）。
- **单文件离线版**：`npm run build:single` 产出单个 HTML，内嵌模型与全部逻辑，可直接分发。

## 快速开始

环境：Node.js ≥ 20。

```bash
npm install
npm run dev        # 开发调试（http://localhost:5173）
npm run build      # 标准网页版，输出 dist/
npm run build:single  # 单 HTML 离线版，输出 dist-single/index.html
npm run preview    # 预览构建产物
```

## 配置 AI 助教

打开页面右上角 **⚙ 设置 → AI 模型与 API**，填入任意 OpenAI 兼容服务的 Base URL、API Key 与模型名即可。配置保存在浏览器 localStorage，不随仓库分发。

## 目录结构

```text
abb-virtual-lab/
├── cad/                 # 原始 CAD 模型（不入库，见下）
├── docs/screenshots/    # README 预览截图
├── scripts/
│   ├── pipeline/        # STEP → GLB 转换与压缩脚本
│   ├── archive/         # 历史旧版转换脚本
│   └── capture-screenshots.mjs  # 无头 Chrome 截图脚本
├── src/
│   ├── ai/              # 知识库与 AI 助教
│   ├── assets/          # 压缩后的 workstation.glb 与 scene-meta.json
│   ├── rapid/           # RAPID 解析器、解释器与类型定义
│   ├── robotics/        # IRB 120 正/逆运动学与仿真引擎
│   ├── tasks/           # 内置实训实验与排错任务
│   ├── ui/              # 示教器、编辑器与设置界面
│   └── viewer/          # Three.js 场景渲染与 3D 标注工具
├── dist/                # 标准网页版构建输出（gitignore）
└── dist-single/         # 单 HTML 离线版构建输出（gitignore）
```

原始 STEP 源文件体积约 147 MB，超过 GitHub 单文件上限，**不随仓库分发**。仓库内直接提供压缩后的 `workstation.glb`；如需从 STEP 重新生成，将源文件放入 `cad/` 后按 `scripts/pipeline/` 内脚本顺序执行。

## 提交规范

统一使用 Conventional Commits，格式 `type(scope): 描述`。常用 type：`feat` / `fix` / `refactor` / `docs` / `style` / `perf` / `test` / `chore` / `build` / `ci`。详细规则与示例见 [CONTRIBUTING.md](CONTRIBUTING.md)。

## 免责声明

本项目为教学用途的非官方实现。ABB、IRB 与 FlexPendant 为 ABB 公司商标，本项目与 ABB 无关联。CAD 模型版权归原工作站所有方。

## License

[MIT](LICENSE)
