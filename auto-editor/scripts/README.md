# AutoEditor 构建与部署

三个脚本，对应三条独立的路：

| 脚本 | 作用 | 何时用 |
|---|---|---|
| `build-web.ps1` | 构建前端到 `web/dist` | 改完前端 |
| `deploy-web.ps1` | 把 `web/dist` 拷到 `TeamCode/src/main/assets/auto/` | 要让**机器人**在 `8080/auto` 提供界面 |
| `serve-web.ps1` | 本地静态预览 `web/dist`（默认 5273） | **没有机器人时看效果**（演示/评审） |

## 为什么产物要放 `assets/auto/`

机器人上的 8080 是 Program & Manage 的 HTTP 服务端，SDK 的 `FtcDashboard` 通过
`WebHandlerRegistrar` + `addAssetWebHandlers(root, "dash")` 从 APK 的 `assets/` 里取文件。
`AutoEditorAttachment` 用的是同一套机制，只是根目录换成 `"auto"`，
所以前端构建产物必须落在 `TeamCode/src/main/assets/auto/`，
且入口文件名必须是 `index.html`（`AutoEditorAttachment` 已经把 `/auto` 与 `/auto/`
两条路径都挂到它上面）。

Vite 的 `base` 已设为 `/auto/`，产物里的资源引用形如 `/auto/assets/index-xxxx.js`，
与挂在 8080 根下的 `/auto` 前缀一致，不需要额外改写。

## 本地预览与机器人预览的差别

- 本地预览（`serve-web.ps1`）没有 8081 的 WebSocket，前端会**自动降级到 mock**
  （见 `src/transport/index.ts` 的 `defaultTransportKind()`），
  界面、拖拽、时间轴回放、状态展示全都能跑，只是数据是内置样例。
- 连机器人时，以 `?ws=ws://<机器人IP>:8081` 显式指定，或让页面同主机推导
  （`defaultWsUrl()` 用 `location.hostname` + 8081）。
