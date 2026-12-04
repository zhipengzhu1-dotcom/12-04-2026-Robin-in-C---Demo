Robin 知更鸟: alive on your desktop, in plain C
==============================================
(中文说明在后面)

Robin stands in a window on your desktop. She breathes, bounces lightly as if
to music, blinks, changes her expression and follows you with her eyes as you
move the camera. Every few seconds she does something: a hop, a twirl, a wave,
a wink with a peace sign. Her hair, skirt and ribbon swing with physics. Press
keys to ask her for a move.

Nothing is keyframed. Every movement is worked out as it runs, from springs,
smooth random motion, physics and inverse kinematics.

All of it is plain C, with no engine and no libraries: the reader for the MMD
model file, the PNG decoder, the skeleton and skinning, the OpenGL renderer,
the rigid-body physics and the motion system. The model is compiled into the
program, so Robin.exe is all there is.


HOW TO START

  1. Unzip the folder. Don't start Robin.exe from inside the zip.
  2. Double-click Robin.exe.
  3. If Windows says "Windows protected your PC", click "More info", then
     "Run anyway". Windows asks because the program isn't signed.

  You need Windows 10 or 11 (64-bit) and graphics with OpenGL 3.3, which
  nearly every PC from the last ten years has. On a slow GPU the program
  lowers its picture quality by itself, so that she keeps moving smoothly.

  The program installs nothing, doesn't use the internet, and writes nothing
  to your PC except the screenshots you take.


CONTROLS  (press F1 in the window to see them)

  Mouse
    left drag ...... turn the camera around her
    right drag ..... move the camera
    wheel .......... closer or farther

  Ask Robin
    Space   hop                 J   jump
    T       twirl               Q   quick turn
    B       look back           W   wave
    V       wink and peace sign
    C       hands to her cheeks
    U       arm up              I   lean in
    X       a surprise
    D       she picks her own moves: on or off (on at the start)

  View
    1 to 8  camera presets
    E       outlines            G   floor           H   shadow
    P       screenshot (saved next to Robin.exe)
    F1      help                Esc quit


IF SOMETHING GOES WRONG

  If the program can't start, a message box says why. The most common reason
  is an old graphics driver without OpenGL 3.3: update it from your graphics
  maker's website. On a laptop with two GPUs, the program asks for the faster
  one.


FOR PROGRAMMERS

  Run "Robin.exe --help" in a terminal for the options: the random seed, the
  window size, the quality, captures to PNG and more.


CREDITS

  Robin (知更鸟) is a character from Honkai: Star Rail, © miHoYo.
  The MMD model was edited by 杏子酱Kyouko and is shared here with the model
  editor's permission. Its terms still apply to you: see NOTICES.txt.
  Parts of the physics are ported from Bullet Physics (zlib licence): see
  NOTICES.txt.



知更鸟：用纯 C 语言，让她在你的桌面上活起来
==========================================

知更鸟站在你桌面上的一个窗口里。她会呼吸，随着节拍轻轻律动，眨眼，变换表情；
你把镜头移到哪里，她的目光就跟到哪里。每隔几秒，她还会自己做点什么：小跳、
转圈、挥手、眨眼比耶……她的头发、裙摆和飘带都由物理模拟驱动。你也可以按键
让她做动作。

这里没有任何预先做好的关键帧动画。每一个动作都是运行时实时算出来的：弹簧、
平滑的随机运动、物理模拟和反向动力学（IK）。

全部用纯 C 语言编写，没有游戏引擎，也没有任何第三方库：MMD 模型文件的读取、
PNG 解码、骨骼与蒙皮、OpenGL 渲染、刚体物理和动作系统，全都是自己写的。
模型本身也编译进了程序，所以整个程序就只有一个 Robin.exe。


如何运行

  1. 先把压缩包解压。不要在压缩包里直接打开 Robin.exe。
  2. 双击 Robin.exe。
  3. 如果 Windows 提示"Windows 已保护你的电脑"，点"更多信息"，再点"仍要运行"。
     程序没有数字签名，所以 Windows 会询问。

  需要 Windows 10 或 11（64 位），以及支持 OpenGL 3.3 的显卡，近十年的电脑
  几乎都支持。显卡较慢时，程序会自动降低画质，让她的动作保持流畅。

  程序不安装任何东西，不联网，除了你截的图，不会往电脑里写任何文件。


操作（在窗口里按 F1 随时查看）

  鼠标
    左键拖动 ...... 围绕她旋转视角
    右键拖动 ...... 平移镜头
    滚轮 .......... 拉近、拉远

  让知更鸟……
    空格    小跳                J   跳跃
    T       转圈                Q   快速转身
    B       回眸                W   挥手
    V       眨眼比耶
    C       捧脸
    U       举手                I   凑近
    X       随机动作
    D       自由发挥：开 / 关（启动时为开）

  画面
    1 到 8  镜头预设
    E       描边                G   地面            H   影子
    P       截图（保存在 Robin.exe 旁边）
    F1      帮助                Esc 退出


遇到问题

  如果程序无法启动，会弹出对话框说明原因。最常见的原因是显卡驱动太旧、不支持
  OpenGL 3.3：请到显卡厂商的网站更新驱动。在双显卡笔记本上，程序会请求使用
  性能更强的那块显卡。


给程序员

  在终端里运行 "Robin.exe --help" 可以看到全部选项：随机种子、窗口大小、画质、
  导出 PNG 等。


致谢

  知更鸟是《崩坏：星穹铁道》中的角色，版权归 miHoYo（米哈游）所有。
  MMD 模型由 杏子酱Kyouko 改造，经模型改造者许可在此分享。模型的使用规约对你
  同样有效：见 NOTICES.txt。
  物理部分有一部分移植自 Bullet Physics（zlib 许可证）：见 NOTICES.txt。
