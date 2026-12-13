# 工作台模块接口

同源 ES 模块 static/drive.js、model3d.js、compare.js 各导出 mount(root, ctx)，只写自己的 root，样式按模块隔离。驾驶常驻，三维和对比共享下方区域，首次显示时挂载，切换用 hidden。各模块自行监听容器尺寸。仅用本地资源。

- ctx.get() 返回 {params,scene,state,history}。请按只读处理，初始 state=null，history=[]，scene={start:{x:0,y:0,yaw:0},obstacles:[]}，C 可在首次挂载时设置示例场景。
- ctx.set(patch) 浅合并并同步广播完整快照。ctx.subscribe(fn) 返回取消函数，首次读取用 get()。A 更换参数时同时置空 state 和 history。C 在重置或换场景时也显式置空两者。
- await ctx.step({params,scene,state,cmd,dt}) 返回新 state，不自动提交。C 排除过期帧后用 ctx.set({state,history}) 提交，history 为 [{cmd,dt}]。服务 POST /api/step 传原字典给 studio.drive.step(payload)，直接返回 JSON 对象，错误为非 2xx {error:中文消息}。
- params 为 {drive,length,width,height,wheel_radius,wheel_width,track,wheelbase,wheels:[{x,y,angle}],max_vx,max_vy,max_wz,max_wheel_speed}。SI，角度 rad，轮速上限 max_wheel_speed 为 rad/s。差速 max_vy=0，wheelbase=null，双舵 track、wheelbase 均 null。轮序和基准滚动方向同 config/vehicles 下四个预设 diff、mecanum、omni4、dual_steer，x 前 y 左，逆时针为正。studio.config.models(params) 返回 (Vehicle, Limits)，presets() 返回按 drive 索引的参数字典。ctx.presets 使用新版默认值。
- scene.obstacles 为 [{x,y,length,width,yaw}]，均为中心坐标。cmd={vx,vy,wz}。state 含 {x,y,yaw,t,wheels:[{speed,steer}],clearance,collision,...}，speed 单位 rad/s，净距不可用为 null。
- GET /api/presets 返回四型字典。POST /api/validate 与 /api/usd 均直接传 params，成功返回校验后的 params 或 USDA 文件。配置通过浏览器下载和读取 JSON。服务仅监听 127.0.0.1，POST 使用 application/json，无跨域支持。

## 三种尺寸模式

GET /api/new 返回按车型索引的新配置，默认 mode=auto。原 GET /api/presets 保留旧字段，供兼容调用。POST /api/load 会校验并迁移旧工作台 JSON 为 fixed，按原比例公式恢复脚轮中心。旧十字全向等与现模板不符的配置会被拒绝。工作台 JSON 与 core 的清单文件使用不同的接口。

- 新增 mode 取 auto、fixed、custom。casters 是脚轮回转中心 [{x,y}]，按左前、右前、左后、右后顺序省略无脚轮位置。flatDeck 为服务端派生标记。保存文件可额外携带 manualBackup，表示当前车型最近一次有效专业配置。页面读取后分开保管，驾驶只使用已校验的当前配置。
- auto 从基准轮位和当前外廓重建 wheels、track、wheelbase、casters。fixed 与 custom 均使用快照中明确的轮位。切入 fixed 时页面复制当时有效坐标。非双舵保持对称，差速纵向，双舵轮向是舵角为零时的几何方向。麦轮手性固定，按网格缩放比例同步修正滚子角。
- ctx.cars 保存各车型最近有效配置。比较时共用当前车身尺寸、驱动轮尺寸和适用限速，其余车按各自模式重新校验。参数或场景变动使已有运行结果失效。保存驾驶录制会锁定录制时的四车快照。
