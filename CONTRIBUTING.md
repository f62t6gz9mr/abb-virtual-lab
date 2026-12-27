# 贡献指南

感谢关注本项目。提交代码前请通读以下规范，PR 会被按同一标准审查。

## 提交规范（Conventional Commits）

### 格式

```text
type(scope): 一句话描述

[可选正文：为什么改、怎么改的、影响范围]
[可选脚注：BREAKING CHANGE: ...]
```

### type 取值

| type | 用途 | 示例 |
| --- | --- | --- |
| `feat` | 新功能 | `feat(simulator): 增加 MoveC 圆弧插补` |
| `fix` | 修 Bug | `fix(rapid): 修复行号偏移一位的报错` |
| `refactor` | 重构（不改行为） | `refactor(viewer): 拆分 scene.ts 渲染循环` |
| `style` | 样式/格式（不改逻辑） | `style(ui): 统一面板圆角变量` |
| `perf` | 性能优化 | `perf(pipeline): GLB 压缩率提升 20%` |
| `test` | 新增/修改测试 | `test(kinematics): 补充奇异点用例` |
| `docs` | 文档 | `docs(readme): 增加单文件版说明` |
| `build` | 构建/依赖 | `build: 升级 vite 8` |
| `chore` | 杂项（不改 src） | `chore: 更新 .gitignore` |
| `ci` | 流水线 | `ci: 增加构建校验` |

### 规则

1. 标题用英文或中文均可，但**不超过 72 字符**，结尾不加句号。
2. `scope` 可选，取模块目录名：`rapid` / `robotics` / `simulator` / `viewer` / `ui` / `ai` / `tasks` / `pipeline`。
3. 一个提交只做一件事；混装改动拆成多个提交。
4. 破坏性变更在标题加 `!`（如 `feat(simulator)!: ...`）并在正文写 `BREAKING CHANGE:` 说明。
5. 提交前必须通过 `npm run build`（含 `tsc --noEmit` 类型检查）。

### 分支与 PR

- 主分支 `main`，功能分支 `feat/xxx`、`fix/xxx`。
- PR 标题同样遵循提交规范；正文说明动机、测试方式与截图（涉及 UI 时）。
- 大改动先在 Issue 里讨论再动手。

## 本地开发

```bash
npm install
npm run dev
```

## 大文件约定

- `cad/` 下的 STEP 源文件（约 147 MB）与 `scripts/pipeline/*.glb` 中间产物**一律不入库**，已在 `.gitignore` 排除。
- 仓库只保留 `src/assets/workstation.glb`（压缩后运行时资源）。
- 新增资源单文件超过 50 MB 时，先开 Issue 讨论方案（Git LFS / 外链）。

## 截图

README 预览图由 `scripts/capture-screenshots.mjs` 生成（无头 Chrome + CDP），修改 UI 后可重跑刷新。
