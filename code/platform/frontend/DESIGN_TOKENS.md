# DESIGN_TOKENS · 平台设计令牌实录（票 109）

> 性质：**落地后真实值记录**（非方案复述）。正源 = `src/styles/main.css`（`--bp-*`/
> 颜色/字号区）+ 各组件 scoped 样式。改动任何令牌须同步本文件与票 109 记录。
> 评审基线 = `.scratch/UI设计评审与优化方案.md`（票 103 视觉底座 / 票 104 颜色令牌 /
> 票 107 断点 / 票 109 可访问性 为本轮四根支柱）。

## 1. 字号阶梯

| 层 | 值 | 用途 | 现状锚点 |
| --- | --- | --- | --- |
| 正文 | 14px | 面板正文/表格/模态/输入框 | `body`、`.data-table`、`.form-input`、`.modal-body`、`.agent-msg` |
| 标签 | 12px | 控件标签/次级说明/按钮 | `.stat-label`、`.form-label`、`.btn`、`.tag`、`.log-line`、`.sidebar-section-title`（票 108 P2-6：11→12px） |
| 微标签 | 11px | **仅限大写英文分类标题/徽标** | `.panel-title`、`.data-table th`（配 uppercase）、`.proj-foot`、`.btn-mini` |
| 数据大字 | 22px | 统计卡数值 | `.stat-value`（mono） |
| 视图标题 | 16px | `.view-head h1` | |

规则：中文**不套 uppercase**（票 108 P2-6 已从 `.sidebar-section-title` 移除；中文微
标签不再用 11px+宽 letter-spacing 组合）。

## 2. 颜色令牌与使用场景（票 103/104 定案）

### 背景（中性近黑，三档）
| 令牌 | 值 | 场景 |
| --- | --- | --- |
| `--bg-root` | `#111214` | 应用底 |
| `--bg-panel` | `#1a1c20` | 面板/侧栏/顶栏 |
| `--bg-elevated` | `#22252a` | 卡片/输入框/悬停前一级 |
| `--bg-hover` | `#2e3138` | 悬停态 |
| `--bg-canvas` | `#101418` | 3D 视口底（比 root 更沉，避免混层） |
| `--bg-diagram` | `#16171a` | 2D 示意画布（航线 SVG/场景预览） |
| `--bg-inset` / `--bg-hud` | `#151a20` / rgba(10,14,18,.72) | HUD/内嵌浮层（半透明读数底） |

### 文本（对比度实测 = 本轮程序化复算，WCAG 4.5:1 判据）
| 令牌 | 值 | root | panel | elevated | 场景 |
| --- | --- | --- | --- | --- | --- |
| `--text-primary` | `#d0d4da` | 12.59 | 11.46 | 10.33 | 正文/数据主值 |
| `--text-secondary`=`--text-muted` | `#8a8f98` | 5.77 | 5.25 | **4.73** | 说明文字/标签（票 103 灰字底线 #8a8f98） |
| `--accent-text` | `#4dbfaa` | 8.34 | 7.59 | 6.84 | 青绿强调文字（选中态/链接） |
| `--danger` / `--danger-text` | `#d97474` / `#e08a8a` | 5.98/7.29 | 5.44/6.64 | **4.91**/5.98 | 危险操作/错误（票 104 提亮后达标） |
| `--warning` / `--warning-text` | `#c49a3c` / `#d9b03f` | 7.17/9.13 | 6.53/8.31 | 5.88/7.49 | 警示 |
| `--success-text` | `#5da87a` | 6.56 | 5.97 | 5.38 | 成功态文字 |
| `--info` | `#6fa8ff` | 7.78 | 7.09 | 6.38 | 中性信息（自动绕障等） |
| `--status-ok/warn/error` | `#46d97a`/`#d9b03f`/`#e05a4a` | ≥8.39/≥7.49/— | 9.32/8.31/— | — | HUD/遥测亮色（非正文） |

最低值 4.73（`--text-secondary` on `--bg-elevated`）≥4.5 → **全部正文令牌 PASS**。
`--text-inverse #111214` 仅用于亮底（琥珀徽标/primary 按钮深字）。

### 强调/语义边线
- 单强调 `--accent #3d9e8e`（dim `#2a7a6d`）；**禁紫**（P0-4 已收口）。
- 语义边框对：`--danger-border #6b3a3a` / `--warning-border #6b5a2a` / `--success-border #3a6b4a` + 12% 透明底（`--*-bg`）。
- 数据可视化序列 `--viz-1..8`（暗底 6+2 色，禁紫；步态图/曲线族用）。

## 3. 圆角规则（票 103 Element Plus 复位）

- 全局方角：`--el-border-radius-base/small/round = 2px`（按钮/输入框/卡片/选择器）。
- 2px 例外：radio 等小控件沿用 EP 2px。
- 圆形保留：`--el-border-radius-circle` = EP 默认 100%——**仅**圆形状态点/编号徽标
  （`.status-dot`、`.topbar-api-dot`、`.vp-btn .num`）。
- 自绘组件（`.toggle-switch` 等）一律 0px 方角。

## 4. 状态标签 outline 样式（票 104 P0-5 定案）

```css
.tag { padding: 1px 7px; font-size: 12px; font-family: var(--mono);
       border: 1px solid var(--border); color: var(--text-secondary); background: transparent; }
.tag.running { border-color: var(--accent-dim);  color: var(--accent-text); }
.tag.done    { border-color: var(--success-border); color: var(--success-text); }
.tag.error   { border-color: var(--danger-border);  color: var(--danger); }
.tag.warn    { border-color: var(--warning-border); color: var(--warning); }
.tag.roadmap { border-style: dashed; }  /* 票110 未实现已排期 */
.tag.ai      { background: var(--accent-soft); }  /* 唯一带底色的特例（AI 标记） */
```
禁实心彩底白字（P0-5 已清零）。

## 5. 数据值等宽规则（票 103 P1-2 定案）

- 全局工具类 `.mono { font-family: var(--mono); font-variant-numeric: tabular-nums; }`。
- 内建等宽：`.stat-value/.stat-unit/.stat-sub`、`.data-table` 时间戳/ID、`.nav-badge`、
  `.progress-val`、`.log-line`、`.proj-item-sub`、`.pane-tag`、`.lc-tick`（图表刻度/浮层）。
- `--mono: "Consolas", "Courier New", "Liberation Mono", monospace`。

## 6. 响应式断点（票 107 落地）

| 名 | 值 | 行为 |
| --- | --- | --- |
| `--bp-sm` | 640px | 预留（当前无专属行为） |
| `--bp-md` | 1024px | 双栏布局统一单列堆叠（`.layout-collapse`：8 视图挂类，main.css 单一媒体源）；MonitorView 双视口上下堆叠（`DUAL_LAYOUT.stacked`，覆层几何同源重排） |
| `--bp-lg` | 1280px | 预留（TopbarGpuBar GPU 栏隐藏档在册） |
| `--bp-desktop-compact` | 1366px | 侧栏自动收窄 48px 图标列（`ui.sidebarPref='auto'` 时 matchMedia 驱动，手动开合钉住）；`.stat-grid` 4→2 列 |
| （装饰档） | 1440px | 顶栏演示装饰件隐藏（chrome-ops/watermark） |
| `--bp-xl` | 1536px | 预留 |

注：CSS `@media` 不支持 `var()`——上述变量为**文档化取值源**，媒体查询以同字面值
落地；调整断点须 main.css `:root` 区+各 `@media`+本文件三处同步（JS 侧
`SIDEBAR_AUTO_COLLAPSE_PX=1366`、MonitorView `BP_MD=1024` 亦同源字面值）。

## 7. 可访问性基线（票 109 落地）

- 键盘焦点：`:focus-visible { outline: 1px solid var(--accent-text); outline-offset: 1px }`
  （`.nav-item` 内缩 -1px）；侧栏导航 div 已升级 role="link"+tabindex+Enter/Space 激活
  +`aria-current="page"`。
- 表单关联：39 对 `label.form-label`→控件 `for/id`（codemod 关联，`al-<视图>-<n>`）；
  分组头（radio/checkbox 组）改 `span.form-label` + `role="group"`+`aria-label`。
- 图标按钮：铃铛/搜索/用户菜单/会话小按钮/折叠开关均有 `aria-label`（title 保留 tooltip）。
- 无障碍豁免清单见票 109 Answer 扫描记录节。
