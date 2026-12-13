# 行为树编辑器

用浏览器打开 `bt_editor.html`。React、Babel、ROSLIB 和 Geist 从 CDN 加载，需要网络连接。图标取自 Reicon 1.2.5 的 Outline 集，授权见 `LICENSE.reicon`。

导入 XML 后，编辑器根据 `main_tree_to_execute` 选择主树；未指定时选择文件内第一棵树。使用“当前树”切换树定义，各树的画布修改会保留。选中当前文件内的 `SubTree` 引用可点击“打开子树”。

`root`、`include` 和 `TreeNodesModel` 不作为行为节点绘制。导出保留根属性、依赖声明、未编辑的树和节点模型，并更新编辑过的树。编辑过的树内部注释和原排版不会保留。外部 XML 依赖仅显示路径、保留声明，不自动读取；引用外部定义的子树会标为未解析。画布仿真不执行子树引用，不可据此判断完整行为树的运行结果。

从节点库点击或拖入节点，也可以用画布上的「添加节点」菜单。桌面菜单可用方向键、回车和 Esc 操作。导入大型树时先收起深层分支，用节点上的加减按钮展开或收起；这不会删除节点或改变 XML 的执行顺序。

ROS2 连接需要已有 rosbridge。要检索话题和消息结构，还需运行 `ros2 run rosapi rosapi_node`。

## 画布优先布局

默认采用画布优先布局（原型 C）。属性和黑板合并在左侧，可用工具栏收起。节点库按需以浮层打开，不改变画布宽度。窄屏默认只显示画布。

如需通过本地 HTTP 预览，从仓库根目录运行 `python3 -m http.server 8765 --bind 127.0.0.1 --directory src/utils/bt_editor`，访问 `http://127.0.0.1:8765/bt_editor.html`。

## 实时监控

从仓库根目录在调试电脑上启动监控服务。首次安装依赖（Python 3.11 或更新版本）：

```bash
python3 -m venv ~/.venvs/bt-editor
~/.venvs/bt-editor/bin/python -m pip install -r src/utils/bt_editor/requirements-monitor.txt
```

之后只需一条命令启动页面和桥接服务：

```bash
~/.venvs/bt-editor/bin/python src/utils/bt_editor/monitor_bridge.py
```

打开 `http://127.0.0.1:8790/`，切到「实时监控」后连接。网页端口 `8790` 与目标的 Groot2 端口 `1667` 不同。监控不需要 rosbridge，也不会运行或编辑行为树：桥只向目标发送 Groot2 的运行树和节点状态读取请求，不读取黑板，不提供写入、断点或强制分支。

- **本机仿真**：默认仿真不运行 Sentry 决策树。需要监控时，用 `ROS_DOMAIN_ID=42 ./start_sim.sh bt_monitor:=true` 显式启用；选择一个未使用的非零域，清除 `ROS_STATIC_PEERS`。该模式限制 ROS 发现到本机，等待仿真 Nav2 可用后启动 `bt_manager`，退出仿真时一同停止。仿真没有裁判输入时不保证会进入指定行为分支。
- **实车**：只连接已经在运行的 `bt_manager`，选择「实车」并填写主机名或 IP 和 Groot2 请求端口；不需要在实车上启动本工具。不监控 Nav2 自己的执行树。仅在可信调试网络使用，不要把 Groot2 端口转发到公网。
- **画布**：运行中整块蓝色，最近观测成功/失败整块绿/红；结果持续显示，直到观测到节点再次运行或出现新结果。节点详情区分上次结果和当前状态。断线时保留树结构、清除状态颜色；自动重连时先读取运行树，再恢复颜色。切回「编辑」会结束监控，保留编辑草稿。
- **日志**：「日志」默认收起，每个连接会话自动保存到当前浏览器（最近 20 个会话，每个最近 300 条，可导出 JSON）。同一次自动重连不新开会话。日志记录约 10 Hz 轮询观察到的变化，不是逐 tick 跟踪，也不提供回放。

可参考 [BehaviorTreeMonitor](https://github.com/riyuexingchennnn/BehaviorTreeMonitor) 了解 WebSocket 与 Groot2 桥接架构。本工具保留独立编辑模式和每个浏览器连接自己的目标；重连后根据发布器标识核对运行树和状态。

## XML 回归检查

需要 Node.js 和 jsdom。可将测试依赖安装在临时目录，不改变项目依赖：

```bash
bt_test_dir=$(mktemp -d)
npm install --prefix "$bt_test_dir" jsdom@26
NODE_PATH="$bt_test_dir/node_modules" node src/utils/bt_editor/test_xml.cjs
```

检查真实 `nav_tree.xml` 的导入与导出、多树保留、子树引用、节点模型、属性转义和无效结构拒绝。

画布中拖动背景或连线可以平移；右键单击连线删除连接。普通单击不会删除连线。选中节点后按 `Delete` 可删除该节点及其连线；在输入框中按 `Delete` 仍只编辑文本。

交互回归检查另需 React 和 Babel（在 jsdom 中挂载编辑器，模拟文件读取）：

```bash
npm install --prefix "$bt_test_dir" react@18 react-dom@18 @babel/core @babel/preset-react
NODE_PATH="$bt_test_dir/node_modules" node src/utils/bt_editor/test_interaction.cjs
```

启动上面的本地服务器后，可在真实 Chromium 中验证菜单延时、左右两侧的安全三角区、键盘操作及窄屏菜单：

```bash
npm install --prefix "$bt_test_dir" playwright-core
NODE_PATH="$bt_test_dir/node_modules" BT_BROWSER=/usr/bin/google-chrome node src/utils/bt_editor/test_browser.cjs
```

监控回归检查分别验证只读桥接和 Chromium 中的状态上色、断线、子树与日志。在另一个终端启动监控服务后运行：

```bash
~/.venvs/bt-editor/bin/python src/utils/bt_editor/test_monitor_bridge.py
NODE_PATH="$bt_test_dir/node_modules" node src/utils/bt_editor/test_monitor_browser.cjs
```
