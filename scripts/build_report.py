"""Create the editable six-page NaviBridger course-design report."""
import argparse, json, math
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from PIL import Image, ImageOps, ImageDraw
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT

ROOT=Path(__file__).resolve().parents[1]
REPO=ROOT
WORK=Path('/data/txy/home/txy/navibridger_reproduction')
OUT=ROOT/'report'; FIG=OUT/'figures'
BLUE='#24476A'; PALE='#E8F0F7'; GOLD='#E8A838'; RED='#C75450'; GREEN='#4B8A71'
SERIF='Noto Sans SC'; SANS='Noto Sans SC'
font_manager.fontManager.addfont('/data/txy/home/txy/.local/share/fonts/cjk/NotoSansSC.ttf')
plt.rcParams['font.family']='Noto Sans SC';plt.rcParams['font.sans-serif']=['Noto Sans SC'];plt.rcParams['axes.unicode_minus']=False

def make_figures():
    FIG.mkdir(parents=True,exist_ok=True)
    # dataflow diagram, reflecting the actual adapter interfaces
    fig,ax=plt.subplots(figsize=(12,4.7));ax.set_xlim(0,12);ax.set_ylim(0,5);ax.axis('off')
    boxes=[(0.15,2.7,1.65,1.25,'前向 RGB 历史\n4 × 3 × H × W'),(2.1,2.7,1.55,1.25,'transform_images\n96 × 96 归一化'),(3.95,2.7,1.55,1.25,'vision_encoder\n256 维条件特征'),(5.8,2.7,1.6,1.25,'Gaussian Prior\n(1, 8, 2)'),(7.7,2.7,1.55,1.25,'DDBM / Heun\n10 步，NFE=19'),(9.55,2.7,1.95,1.25,'get_action\n8 个二维路点')]
    for x,y,w,h,t in boxes:
        ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0.08',fc=PALE,ec=BLUE,lw=1.4));ax.text(x+w/2,y+h/2,t,ha='center',va='center',fontsize=9)
    for i in range(len(boxes)-1):
        x,y,w,h,_=boxes[i]; nx,ny,nw,nh,_=boxes[i+1]
        ax.add_patch(FancyArrowPatch((x+w+0.03,y+h/2),(nx-0.04,ny+nh/2),arrowstyle='-|>',mutation_scale=12,color=BLUE,lw=1.2))
    ax.add_patch(FancyBboxPatch((2.1,.45),3.35,1.15,boxstyle='round,pad=.08',fc='#FFF4DD',ec=GOLD,lw=1.4));ax.text(3.78,1.02,'Goal RGB / 拓扑候选节点图像\n视觉距离头 → closest / subgoal',ha='center',va='center',fontsize=9)
    ax.add_patch(FancyArrowPatch((3.78,1.68),(4.7,2.62),connectionstyle='arc3,rad=-.12',arrowstyle='-|>',mutation_scale=12,color=GOLD,lw=1.4))
    ax.add_patch(FancyBboxPatch((7.7,.45),3.8,1.15,boxstyle='round,pad=.08',fc='#FBEAEA',ec=RED,lw=1.4));ax.text(9.6,1.02,'NoMaD 风格高层选择（外接）\nPD 两坐标控制（移植）→ Jackal / Gazebo',ha='center',va='center',fontsize=9)
    ax.add_patch(FancyArrowPatch((10.55,2.62),(9.8,1.68),connectionstyle='arc3,rad=.12',arrowstyle='-|>',mutation_scale=12,color=RED,lw=1.4))
    ax.text(6,4.55,'实际部署数据流：NaviBridger 局部网络 + 外部视觉拓扑选择与底层控制',ha='center',fontsize=12,fontweight='bold')
    fig.tight_layout();fig.savefig(FIG/'system_pipeline.png',dpi=190,bbox_inches='tight');plt.close(fig)
    # Real long route path from summary records, no inferred route smoothing
    p=WORK/'outputs/citysim_topological_navigation/final_uninterrupted_01/summary.json'
    d=json.loads(p.read_text());r=d['records']
    fig,ax=plt.subplots(figsize=(8.5,5.2));x=[z['x'] for z in r];y=[z['y'] for z in r]
    ax.plot(x,y,color='#2878B5',lw=2,label='Jackal 真实位姿轨迹');ax.scatter([0,45,45,35],[0,0,-45,-45],marker='x',s=55,color=RED,label='记录路线转折 / 目标参考')
    ax.scatter(x[0],y[0],c=GREEN,s=55,label='起点');ax.scatter(x[-1],y[-1],c=RED,s=55,label='最终位置')
    for i in [0,200,400,600,800,949]:
        if i<len(r):ax.annotate(str(i), (x[i],y[i]),fontsize=7,xytext=(4,4),textcoords='offset points')
    ax.set_xlabel('Gazebo world x (m)');ax.set_ylabel('Gazebo world y (m)');ax.set_title('CitySim 长路线单次轨迹（车道辅助开启）');ax.axis('equal');ax.grid(alpha=.25);ax.legend(fontsize=8,loc='best');fig.tight_layout();fig.savefig(FIG/'long_route_track.png',dpi=190);plt.close(fig)
    # Selected RGB views from actual online run
    base=WORK/'outputs/citysim_topological_navigation/final_uninterrupted_01'
    names=['frame_0001.png','frame_0401.png','frame_0601.png','frame_0950.png']
    ims=[]
    for nm in names:
        im=Image.open(base/nm).convert('RGB');im.thumbnail((640,360));canvas=Image.new('RGB',(660,400),'white');canvas.paste(im,((660-im.width)//2,12));ImageDraw.Draw(canvas).text((12,374),nm,fill='black');ims.append(canvas)
    contact=Image.new('RGB',(1320,800),'white')
    for i,im in enumerate(ims):contact.paste(im,((i%2)*660,(i//2)*400))
    contact.save(FIG/'long_route_rgb_examples.jpg',quality=92)
    # route oracle
    shutil_paths=[REPO/'generated/oracle_comparison.png',REPO/'generated/oracle_inputs.png',REPO/'generated/abc_routes_subgoals.png']
    return d

# Common DOCX helpers
def setfont(run,size=9.5,bold=False,color=None,fontname=SERIF):
    run.font.name=fontname;run._element.get_or_add_rPr().rFonts.set(qn('w:eastAsia'),fontname);run.font.size=Pt(size);run.bold=bold
    if color:run.font.color.rgb=RGBColor.from_string(color)
    return run

def build_docx(args,longdata):
    doc=Document();sec=doc.sections[0];sec.page_width=Cm(21);sec.page_height=Cm(29.7);sec.top_margin=Cm(1.45);sec.bottom_margin=Cm(1.4);sec.left_margin=Cm(1.75);sec.right_margin=Cm(1.75);sec.header_distance=Cm(.55);sec.footer_distance=Cm(.55)
    normal=doc.styles['Normal'];normal.font.name=SERIF;normal._element.rPr.rFonts.set(qn('w:eastAsia'),SERIF);normal.font.size=Pt(10.0);normal.paragraph_format.line_spacing=1.10;normal.paragraph_format.space_after=Pt(4)
    for st,sz in [('Heading 1',13),('Heading 2',10.5)]:
        s=doc.styles[st];s.font.name=SANS;s._element.rPr.rFonts.set(qn('w:eastAsia'),SANS);s.font.size=Pt(sz);s.font.bold=True;s.font.color.rgb=RGBColor.from_string('24476A');s.paragraph_format.space_before=Pt(6);s.paragraph_format.space_after=Pt(3)
    hp=sec.header.paragraphs[0];setfont(hp.add_run('深度学习课程设计｜2026 秋季'),8,color='667085');fp=sec.footer.paragraphs[0];fp.alignment=WD_ALIGN_PARAGRAPH.CENTER;setfont(fp.add_run('田晓羽 · 2026439040     '),8,color='667085');fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE');fp._p.append(fld)
    def p(text,size=None,bold=False,align=None):
        z=doc.add_paragraph();
        if align is not None:z.alignment=align
        setfont(z.add_run(text),size or 10.0,bold);return z
    def h(text,level=1):doc.add_heading(text,level)
    def page():doc.add_page_break()
    def pic(path,caption,width=17.3):
        z=doc.add_paragraph();z.alignment=WD_ALIGN_PARAGRAPH.CENTER;z.paragraph_format.space_after=Pt(1);z.add_run().add_picture(str(path),width=Cm(width));p(caption,8.5,align=WD_ALIGN_PARAGRAPH.CENTER)
    def table(headers,rows,size=8.8):
        t=doc.add_table(rows=1,cols=len(headers));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.style='Table Grid'
        for c,txt in zip(t.rows[0].cells,headers):
            c.text='';setfont(c.paragraphs[0].add_run(str(txt)),size,True,'FFFFFF');shade=OxmlElement('w:shd');shade.set(qn('w:fill'),'24476A');c._tc.get_or_add_tcPr().append(shade)
        for vals in rows:
            cells=t.add_row().cells
            for c,txt in zip(cells,vals):c.text='';setfont(c.paragraphs[0].add_run(str(txt)),size)
        for row in t.rows:
            row._tr.get_or_add_trPr().append(OxmlElement('w:cantSplit'))
            for c in row.cells:
                c.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
                for par in c.paragraphs:par.paragraph_format.space_after=Pt(1);par.paragraph_format.space_before=Pt(1);par.paragraph_format.line_spacing=1.0
        doc.add_paragraph().paragraph_format.space_after=Pt(0)
    metrics=json.loads((ROOT/'generated/metrics.json').read_text())
    # Page 1
    p('深度学习课程设计',21,True,WD_ALIGN_PARAGRAPH.CENTER);p('基于 NaviBridger 的视觉导航方法复现与仿真验证',16,True,WD_ALIGN_PARAGRAPH.CENTER);p('Reproduction and Simulation Evaluation of NaviBridger for Visual Navigation',10,align=WD_ALIGN_PARAGRAPH.CENTER);p('2026 年秋季',12,align=WD_ALIGN_PARAGRAPH.CENTER)
    p(f'姓名：{args.name}　　学号：{args.student_id}　　班级：{args.class_name}',10,align=WD_ALIGN_PARAGRAPH.CENTER);p('代码仓库：https://github.com/Xiaoyuttttt/deep_l_navi',8.5,align=WD_ALIGN_PARAGRAPH.CENTER)
    h('摘要')
    p('视觉目标导航要求机器人依据当前 RGB 观测和目标图像生成可执行动作。NaviBridger 针对常规扩散策略从高斯噪声开始、与目标动作分布差异较大且有效动作稀疏的问题，引入信息先验并以去噪扩散桥模型（DDBM）将先验动作映射到目标动作分布。本课程设计复用了公开 Gaussian 预训练权重及官方推理组件，在 Gazebo Classic 的 CitySim 场景中接入 Jackal RGB 相机，并将 NaviBridger 局部策略与外部 NoMaD 风格拓扑子目标选择、PD 两坐标控制器组合。固定路口观测的 24 次离线推理中，Goal 节点 78、80、85 对应右转方向一致性分别为 8/8、8/8、0/8。在线纯 RGB 失败案例在第 311 步停止，终点误差 22.61 m；另一条 950 步长路线到达误差 0.33 m，但启用了图像车道辅助，不能视为 NaviBridger 单独导航成功。实验说明目标图选择显著影响局部动作方向，高层视觉导航与控制执行仍是系统瓶颈。本工作未训练新权重，也未复现论文全部基准。')
    p('关键词：视觉导航；NaviBridger；扩散桥模型；Gaussian Prior；CitySim',8.8)
    h('1　问题背景与研究动机')
    p('目标图导航把“走到指定位置”转化为“根据观测图像和目标图生成动作序列”。许多系统使用高层规划器选择子目标，再由局部策略预测短时路径。NoMaD 研究了基于扩散策略的目标条件导航与探索；NaviBridger 进一步指出，从标准高斯噪声逐步去噪时，源分布与有效动作分布可能不匹配，且有效动作较稀疏会增加学习难度和推理修正量。其研究问题是：能否从更有信息的动作先验出发，通过 DDBM 形成更贴近目标动作分布的导航轨迹？')
    p('本实践按复现作业开展：核对论文与开源实现，严格加载 Gaussian 权重，在真实保存的 RGB 与 CitySim 日志上做离线轨迹生成和闭环分析。报告中的 A/B/C 子目标实验仅作为额外系统诊断，不作为 NaviBridger 的算法贡献。')
    # Page2
    page();h('2　NaviBridger 方法及核心技术')
    p('NaviBridger 由特征提取、先验动作生成和 DDBM 三部分组成。当前/历史 RGB 与可选 Goal RGB 经视觉编码形成条件特征；源策略给出动作先验 aₛ；条件去噪网络逐步将该先验桥接到训练目标动作分布，输出一段局部路径。DDBM 的关键是学习从源分布到目标分布的转换，不只是把标准扩散采样器换一个名称。')
    table(['先验策略','论文中的构造概念','本次复现状态'],[
      ['Gaussian','标准高斯白噪声；无结构先验时保持兼容','实际使用预训练 Gaussian 权重与噪声输入'],
      ['Rule-based','依据路径长度/运动类型构造规则化抛物线动作先验','未运行对应权重或完成该先验训练'],
      ['Learning-based','轻量 CVAE 学习源动作分布','未运行对应权重或完成该先验训练']])
    p('因此，本报告只能声称复现了 Gaussian 权重推理接口，不能声称三种先验均已训练或比较。论文报告了多种先验与仿真/真实场景评估；本次 CitySim 不是原论文的基准复现实验，数据采集、控制桥接和场景设置均为本机自建适配。')
    pic(FIG/'system_pipeline.png','图 1　按实际代码整理的数据流。黄色模块为外接高层视觉节点选择，红色模块为环境适配的控制执行；两者不是 NaviBridger 原始网络。',17.2)
    h('2.1　从网络输出到局部动作')
    p('官方 get_action 对模型输出逐维反归一化：Δa=(z+1)/2×(a_max−a_min)+a_min，再沿预测时间累加为路径点；上游配置范围为 a_min=(−2.5,−4)、a_max=(5,4)。本次随后使用 0.225 m 动作尺度映射到控制器轨迹，坐标约定为机器人前向 x、左向 y。不能将 Gaussian 原始噪声或 DDBM 归一化输出直接当作米制路径。')
    # Page3
    page();h('3　代码复现与实验环境')
    p('模型配置为 96×96 图像、context_size=3、8 个二维预测点、256 维编码、Gaussian prior、10 次扩散迭代；实际推理接口输入 4 张 RGB（12 通道），对应当前及历史观测。权重严格加载，无缺失或多余参数；模型约 19.07 M 参数。运行环境为 Python 3.10、PyTorch 2.5.1、Torchvision 0.20.1、Diffusers 0.11.1，8 张 GPU 可见；实际推理脚本使用 cuda:0（不依赖多卡）。')
    table(['环节','真实函数 / 张量','核对结果'],[
      ['RGB 预处理','官方 transform_images；历史观测 (1,12,96,96)，Goal (1,3,96,96)','4 张 RGB 拼接；缩放至 96×96；ToTensor 与 ImageNet 均值/方差归一化'],
      ['条件特征','model(vision_encoder) → (K,256)','候选节点图像逐个与相同历史观测配对'],
      ['视觉距离','model(dist_pred_net) → (K,)','用于候选排序的预测分数；不是米制距离'],
      ['局部生成','torch.randn(1,8,2) → karras_sample(Heun) → (1,8,2)','10 steps，本次函数返回 NFE=19；固定随机种子做离线对照'],
      ['动作映射/控制','官方 get_action → 8 个二维点；乘 0.225 m；控制器选第 2 点','移植 NoMaD PD 两坐标分支；v≤0.3 m/s、|ω|≤0.4 rad/s；不是 Pure Pursuit']])
    h('3.1　仿真环境和高层规划')
    p('使用 Gazebo Classic、OSRF CitySim 城市场景与 Jackal 前向 RGB 相机；采集时关闭动态行驶车辆，静态停放车辆仍保留。拓扑图从 345 个连续相机帧按仿真时间约 1.5 s 抽帧形成 173 个节点。此为参考 NoMaD 时间抽帧思想的实现，不是逐字运行官方 create_topomap.py。高层每轮在半径 4 的候选节点窗口中计算 NaviBridger 距离分数并选 argmin，低于阈值 3 时尝试推进一个节点。')
    p('NoMaD 风格拓扑选择器、Gazebo 图像/控制桥接、PD 控制均为模型外部适配。在线节点选择与局部控制只使用 RGB、模型输出和历史状态；Ground Truth 位姿只用于初始路线布置、离线误差统计和诊断图。')
    pic(FIG/'long_route_rgb_examples.jpg','图 2　CitySim + Jackal 长路线真实相机帧（起步、直道、转弯后与终点附近）。',16.8)
    p('课程 PDF 原件未出现在工作区；版式和提交要求依照用户提供的课程说明截图/文本。此前草稿曾将 A/B/C 作为中心，已按本任务改为论文复现主线。',8.2)
    # Page4
    page();h('4　实验一：固定 RGB 的局部动作生成')
    p('选取同一时刻连续观测节点 73–76，固定历史 RGB，并用真实采集的节点 78、80、85 图像作为三种 Oracle Goal。每个 Goal 使用随机种子 0–7，共 24 次预训练推理；不启动车辆。真实路线和目标局部坐标由真值位姿仅用于离线评估。')
    pic(REPO/'generated/oracle_inputs.png','图 3　固定历史 RGB 及三张真实 Goal RGB。',16.6)
    pic(REPO/'generated/oracle_comparison.png','图 4　8 个随机种子的米制局部预测轨迹与离线记录路线。',16.8)
    rows=[]
    for x in metrics['oracle']:
        g=x['goal'];sel=json.loads((ROOT/f'data/oracle/goal_{g}_selection.json').read_text());gy=sel['goal_local_xy_m'][1]
        rows.append([f'{g}',f"{x['distance_score']:.2f}",f'{gy:+.2f}',f"{x['endpoint_mean_m'][1]:+.3f} ± {x['endpoint_std_m'][1]:.3f}",f"{x['right_turn_count']}/8"])
    table(['Goal 节点','模型分数¹','目标 y (m)','预测末点 y (m)','右转方向'],rows,8)
    p('结果：Goal 78、80 的轨迹 8/8 向右，Goal 85 为 0/8 向右；末点 y 均值分别约 −0.379、−0.205、+0.130 m。Goal 85 的远距离视图使生成轨迹偏左，说明目标图选择能明显影响局部动作方向。距离头分数 12.42、17.56、14.98 并不随目标路线上距离单调变化，故这里只把它用作模型排序分数。',8.7)
    p('¹ 分数单位未标定为米；预测末点基于官方动作反归一化和 0.225 m 尺度。方向一致性不等于可通行性或机器人成功转弯。',8)
    # Page5
    page();h('5　实验二：Gazebo 在线导航结果')
    p('纯 RGB 在线 NoMaD 风格节点选择 + NaviBridger Gaussian 局部动作案例记录 311 步后因机器人偏出南向道路且视觉定位滞后而停止。日志终点真值为 (48.06, −26.11) m，距目标误差 22.61 m；记录显示首次转弯后在道路段出现漂移。该次失败没有成功到达，未据此判断碰撞。')
    # table for pure RGB
    table(['在线试验','步数/状态','终点误差','说明'],[
      ['纯 RGB，原始节点选择','311；路线偏离后停止','22.61 m','radius=4、阈值3；无车道辅助；PD 两坐标控制'],
      ['纯 RGB，单调约束','450；步数上限','14.47 m','Subgoal 不回退，但 450 步仍未到达'],
      ['纯 RGB，对照组','450；步数上限','16.22 m','同地图与接口；单次运行，不构成统计结论']])
    p('单调组回退数由对照组 90 次降为 0，但终点误差仅在这两次轨迹中较小，且都未到达。单调组后期 Subgoal 保持在 108，而当前视觉 closest 落在 86 附近，说明单调推进会造成目标落后/不更新风险；它减少编号回退，不保证高层定位正确。每个设置均单次运行。')
    pic(FIG/'long_route_track.png','图 5　单次长路线的 Gazebo world 坐标轨迹；折线路线参考点及真实运动轨迹。',16.2)
    p('另一独立的长路线日志记录 950 步，按相邻 Ground Truth x-y 位姿计算实际行驶约 98.85 m，最终误差 0.33 m，并经过两个 90° 转弯。但该实验明确启用 lane_assist=True（基于画面车道中心的修正），并有单独的航向恢复与后续转弯延迟设置；故只能报告为“含图像车道辅助的组合系统一次到达”，不能称为纯 NaviBridger 成功。坐标路线初始设为 (0,0)→(45,0)→(45,−45)→(35,−45)，但 summary 标记目标坐标 provisional；实际路程略长于几何折线约 90 m。')
    # Page6
    page();h('6　讨论、局限与结论')
    h('6.1　证据支持的发现',2)
    p('第一，NaviBridger Gaussian 预训练模型可以在本机环境完成图像预处理、视觉编码、距离预测、DDBM 采样和官方动作尺度转换。第二，固定 RGB 的 Oracle 对照中，目标图改变导致局部预测从右弯转为偏左；同一目标 8 个种子方向一致，因而该案例不是单次随机噪声偶然造成。第三，纯 RGB 长距离闭环仍失败，单调子目标实验只减少回退，没有证明机器人到达能力提升。第四，加入图像车道辅助后另有一次长路线接近目标，但该结果属于组合系统。')
    h('6.2　局限与后续工作',2)
    p('本次只运行 Gaussian 公开权重，未训练网络、未复现 Rule-based/CVAE 权重，也未按论文数据集和指标复现实验；CitySim 场景、拓扑图、控制器及初始/终点与论文评测不相同。在线对照每组 n=1，无法估计成功率或统计显著性。NoMaD 距离阈值 3 未针对 NaviBridger 分数标定；PD 分支和 lane assist 也会影响最终运动。后续应先增加多随机种子/多路口实验，标定视觉分数与路线进度关系，分开评估局部网络、子目标选择和底层跟踪，并在报告中保留失败轨迹。')
    h('结论')
    p('本课程设计完成了 NaviBridger 论文方法梳理、Gaussian 预训练推理复现、真实 RGB 固定输入实验和 CitySim + Jackal 闭环证据整理。结果呈现了模型对 Goal 图的局部方向响应，也暴露了纯 RGB 长距离导航中的高层定位与执行困难。论文所述 DDBM/多先验是上游工作；本次贡献是面向课程的系统接入、数据核查、复现实验和失败分析，而非新算法。')
    h('参考文献与来源声明',2)
    p('[1] Ren H. et al. Prior Does Matter: Visual Navigation via Denoising Diffusion Bridge Models. CVPR, 2025. https://arxiv.org/abs/2504.10041；代码：https://github.com/hren20/NaiviBridger。',7.8)
    p('[2] Sridhar A. et al. NoMaD: Goal Masked Diffusion Policies for Navigation and Exploration. arXiv:2310.07896, 2023. https://arxiv.org/abs/2310.07896。 [3] OSRF CitySim: https://github.com/osrf/citysim。',7.8)
    p('使用声明：采用公开论文、代码和 Gaussian 权重；AI 编程助手参与代码整理、数据统计及报告撰写。报告不声称复现全部论文实验或原创 NaviBridger/NoMaD 算法。课程要求 PDF 未找到实体文件，内容按已提供任务书文本和图片编写。',7.8)
    OUT.mkdir(parents=True,exist_ok=True);doc.save(args.output)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--name',default='田晓羽');ap.add_argument('--student-id',default='2026439040');ap.add_argument('--class-name',default='电子信息一班');ap.add_argument('--output',type=Path,default=OUT/'2026439040-田晓羽.docx');a=ap.parse_args()
    longdata=make_figures();build_docx(a,longdata);print(a.output)
if __name__=='__main__':main()
