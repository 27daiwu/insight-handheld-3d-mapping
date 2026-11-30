// i18n.js — the single string table. t(key, {param}) -> string; falls back to zh, then to the key.
// Add a language by adding a dict under STR (e.g. STR.en) and calling setLang('en'); technical terms (LOD, TSDF, RGB ...) stay English.
const STR = {
  zh: {
    'app.title': 'Insight 三维重建', 'app.sub': '建图控制台 P1.5', 'common.loading': '加载中…', 'common.close': '关闭',
    'top.dataset': '数据集', 'top.run': '重建结果', 'top.pick': '— 选择 —', 'top.toggle.left': '左侧面板 [', 'top.toggle.right': '右侧面板 ]', 'top.toggle.dock': '底部面板 `',
    'conn.live': '实时连接', 'conn.connecting': '连接中…', 'conn.reconnecting': '重连中…', 'conn.polling': '轮询模式', 'conn.offline': '后端离线', 'conn.tip': '与后端的事件流 (SSE) 连接状态',
    'left.title': '数据集与重建', 'right.title': '视图与分析',
    'ds.title': '数据集', 'ds.none': '没有找到数据集', 'ds.runs': '{n} 个结果', 'ds.cache': '已有缓存（可加速重建）', 'ds.quality.tip': '数据质量（来自 session 质检报告）',
    'quality.ok': '良好', 'quality.warn': '警告', 'quality.fail': '失败', 'quality.unknown': '未知',
    'form.title': '新建重建', 'form.run': '▶ 开始重建', 'form.reset': '恢复默认', 'form.reset1': '恢复该项默认值', 'form.tag': '标签 (tag)', 'form.tag.ph': '可选，如 test1',
    'form.pick': '请先在上方选择数据集', 'form.target': '目标：{id}', 'form.changed': '{n} 项已修改', 'form.invalid': '参数有误，请修正后再提交', 'form.advanced': '高级参数 ({n})',
    'form.started': '已提交：{id}', 'form.fail': '提交失败',
    'preset.title': '预设', 'preset.default': '默认 (10 mm)', 'preset.quick': '快速预览', 'preset.large': '大场景 (blocks)',
    'preset.default.tip': '全部参数恢复默认（体素 10 mm）', 'preset.quick.tip': '2 cm 体素、抽帧、跳过评估：几分钟内出结果', 'preset.large.tip': '分块 TSDF：显存受控，适合大场景/长序列',
    'v.required': '必填数字', 'v.int': '需为整数', 'v.min': '不得小于 {v}', 'v.max': '不得大于 {v}',
    'runs.title': '运行历史', 'runs.none': '还没有重建结果', 'runs.none.ds': '该数据集还没有重建结果', 'runs.delete': '删除此结果', 'runs.confirm': '确定删除 {id}？原始数据不受影响。', 'runs.deleted': '已删除', 'runs.imported': '导入',
    'state.queued': '排队', 'state.running': '运行中', 'state.done': '完成', 'state.failed': '失败', 'state.cancelled': '已取消',
    'tab.layers': '图层', 'tab.measure': '测量', 'tab.quality': '质量', 'tab.export': '导出',
    'sec.layers': '图层', 'sec.render': '渲染', 'sec.clip': '高度切片', 'sec.scene': '场景',
    'layer.points': '点云', 'layer.mesh': '网格', 'layer.trajectory': '轨迹', 'layer.points.tip': '融合点云 (map.ply)', 'layer.mesh.tip': '三角网格 (mesh.ply 及后处理版本)', 'layer.traj.tip': '相机轨迹折线、起终点、悬停显示视锥',
    'mesh.variant': '网格版本', 'mesh.variant.tip': 'original=原始高精度；clean=清理后；lod=抽稀版本', 'variant.original': '原始 original', 'variant.clean': '清理 clean', 'variant.lod1': 'LOD1', 'variant.lod2': 'LOD2',
    'lod.title': '加载精度', 'lod.tip': '先加载 LOD0，再后台升级', 'lod.auto': '自动', 'lod.auto.tip': '先 LOD0，随后后台升级到 LOD2', 'lod.0.tip': '仅 LOD0（≤1M 点，最快）', 'lod.full': '原始', 'lod.full.tip': '网格：流式加载 mesh.ply 全精度',
    'view.color': '着色模式', 'color.rgb': 'RGB', 'color.height': '高度', 'color.depth': '深度', 'color.normal': '法线', 'color.flat': '单色',
    'color.rgb.tip': '采集颜色', 'color.height.tip': '按 z 高度伪彩', 'color.depth.tip': '按到相机距离伪彩', 'color.normal.tip': '法线方向着色', 'color.flat.tip': '统一灰色（看形状）',
    'view.pointsize': '点大小', 'view.atten': '近大远小', 'view.atten.tip': '点大小随距离衰减', 'view.light': '光照', 'view.light.tip': '头灯 + 半球光', 'view.wire': '线框', 'view.wire.tip': '网格线框叠加（≤2.5M 三角形）', 'view.wire.big': '网格过大，线框已禁用（请选用 LOD 版本）',
    'view.bg': '背景', 'bg.dark': '深色', 'bg.black': '黑色', 'bg.gray': '灰色', 'bg.white': '白色', 'view.bbox': '包围盒', 'view.axes': '坐标轴 (X红 Y绿 Z蓝)', 'view.fov': '视场角',
    'clip.title': 'Z 切片', 'clip.tip': '只显示 min~max 高度范围内的内容（隐藏天花板）', 'clip.max': '上限', 'clip.min': '下限', 'clip.ceiling': '隐藏天花板', 'clip.ceiling.tip': '上限设为 80%',
    'vp.fit': '适应窗口 (F)', 'vp.top': '俯视 (1)', 'vp.front': '前视 (2)', 'vp.side': '侧视 (3)', 'vp.iso': '等轴测 (4)', 'vp.measure': '两点测距 (M)', 'vp.shot': '截图', 'vp.help': '快捷键 (?)', 'vp.canvas': '三维视图',
    'vp.empty.title': '未加载重建结果', 'vp.empty.sub': '在左侧选择数据集，或选择已有结果；也可新建重建。', 'vp.err.title': '三维视图不可用', 'vp.loading': '正在加载…', 'vp.lost': 'WebGL 上下文丢失，正在恢复…', 'vp.run.fail': '加载结果失败',
    'vp.building': '服务端构建中…', 'vp.upgrading': '升级精度…', 'vp.retry': '重试', 'vp.shot.ok': '截图已保存', 'vp.shot.err': '截图失败',
    'vp.hint.a': '测量：点击第一个点 (Esc 取消)', 'vp.hint.b': '测量：点击第二个点',
    'traj.play': '播放轨迹', 'traj.scrub': '轨迹时间轴', 'traj.clear': '关闭相机视锥', 'traj.hint': '轨迹 {n} 帧 · {len} m · 拖动查看相机视锥', 'traj.hover': '悬停',
    'meas.start': '开始测量 (M)', 'meas.stop': '退出测量 (M)', 'meas.idle': '点击“开始测量”，然后在三维视图中依次点击两点。', 'meas.csv': '导出 CSV', 'meas.clear': '清空', 'meas.clear.confirm': '删除全部测量？',
    'meas.disclaimer.title': '地图内距离', 'meas.disclaimer': '地图内距离（未经过实测参考校验，不代表绝对精度）。填写实测参考值后显示相对误差。',
    'meas.none': '暂无测量', 'meas.norun': '请先加载重建结果', 'meas.label': '标签', 'meas.label.ph': '标签', 'meas.ref': '参考值', 'meas.ref.ph': '实测 m', 'meas.ref.tip': '输入真实测量值（米）以计算误差百分比', 'meas.unverified': '未校验',
    'meas.delete': '删除', 'meas.err': '保存失败', 'meas.save.fail': '测量未能保存到服务端（仅本地显示）',
    'q.norun': '请先加载重建结果', 'q.none': '该结果没有质量报告', 'q.nomesh': '没有 mesh_quality（网格后处理未运行）', 'q.acc': '精度说明', 'q.summary': '概要', 'q.mesh': '网格质量 mesh_quality',
    'exp.layer': '内容', 'exp.format': '格式', 'exp.frame': '坐标系', 'exp.frame.world': 'VIO 世界 (z 向上)', 'exp.frame.yup': 'y 向上', 'exp.frame.tip': 'GLB 固定使用 y 向上；其余默认 VIO 世界坐标',
    'exp.frame.note': '导出文件均为 VIO 世界坐标（米，z 向上），与测量值一致。', 'exp.go': '下载', 'exp.started': '已开始下载', 'exp.quick': '快捷导出',
    'exp.exact': 'original+PLY 直接流式输出未经修改的原始文件。', 'exp.glb': 'GLB 为 y 向上坐标（用于 Web/Blender 预览）。',
    'exp.l.points': '点云', 'exp.l.mesh': '网格', 'exp.l.trajectory': '轨迹', 'exp.l.report': '报告 (JSON)', 'exp.l.measurements': '测量', 'exp.l.bundle': '全部打包 (ZIP)',
    'dock.title': '任务与日志', 'dock.jobs': '任务', 'dock.logs': '日志', 'dock.res': '资源', 'dock.collapse': '折叠/展开底部面板', 'dock.resize': '拖动调整高度',
    'job.none': '没有任务。在左侧选择数据集并点击“开始重建”。', 'job.cancel': '取消', 'job.cancel.confirm': '取消任务 {id}？', 'job.cancelled': '已发送取消请求', 'job.elapsed': '用时', 'job.eta': '剩余', 'job.skipped': '跳过',
    'job.done': '重建完成：{id}', 'job.failed': '重建失败：{id}',
    'log.title': '统一日志', 'log.level': '级别', 'log.all': '全部级别', 'log.run': '运行', 'log.run.all': '全部运行', 'log.search': '搜索日志…', 'log.auto': '自动滚动', 'log.clear': '清空', 'log.save': '保存', 'log.saved': '已保存 {n} 行',
    'res.cores': '核', 'res.disk': '磁盘', 'res.free': '可用', 'res.na': '无', 'res.nogpu': '未检测到 GPU', 'res.jobrss': '任务内存', 'res.jobgpu': '任务显存', 'res.gpu.tip': 'GPU 利用率', 'res.cpu.tip': 'CPU 利用率', 'res.vram.tip': '显存占用 (GiB)',
    'help.title': '快捷键与操作', 'help.foot': '输入框内快捷键不生效。三维视图支持触摸：单指旋转，双指平移/缩放。',
    'sc.fit': '适应窗口', 'sc.top': '俯视', 'sc.front': '前视', 'sc.side': '侧视', 'sc.iso': '等轴测', 'sc.measure': '开始/退出两点测距', 'sc.cancel': '取消当前测量 / 关闭帮助', 'sc.delete': '删除选中的测量',
    'sc.points': '显示/隐藏点云', 'sc.mesh': '显示/隐藏网格', 'sc.traj': '显示/隐藏轨迹', 'sc.bbox': '包围盒', 'sc.light': '光照', 'sc.wire': '线框', 'sc.color': '循环着色模式', 'sc.clip': 'Z 切片开关',
    'sc.fly': '漫游（移动 / 升降）', 'sc.shot': '截图 PNG', 'sc.panels': '切换左 / 右 / 底部面板', 'sc.help': '本帮助', 'sc.mouse.k': '鼠标', 'sc.mouse': '左键旋转 · 右键/Shift+左键平移 · 滚轮缩放(指向光标) · 双击重设旋转中心',
  },
};
let lang = 'zh';
export function setLang(l) { if (STR[l]) lang = l; }
export function t(key, p) {
  let s = (STR[lang] && STR[lang][key]) ?? STR.zh[key] ?? key;
  if (p) s = s.replace(/\{(\w+)\}/g, (_, k) => (p[k] ?? ''));
  return s;
}
export const STRINGS = STR;
