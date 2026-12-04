# Robin 知更鸟, alive, in plain C

<p align="center">
  <img src="media/robin.gif" height="420" alt="Robin waves, twirls and winks with a peace sign">
  <img src="media/face.jpg" height="420" alt="Robin waving at the camera, close up">
</p>

Robin from *Honkai: Star Rail* stands in a window on your desktop. She breathes, bounces lightly as if
to music, blinks, changes her expression and follows you with her eyes as you move the camera. Every few
seconds she does something: a hop, a twirl, a wave, a wink with a peace sign. Her hair, skirt and ribbon
swing with physics, and you can ask her for a move from the keyboard.

Nothing is keyframed. Every movement is worked out as it runs, from springs, smooth random motion,
physics and inverse kinematics.

**All of it is plain C11, with no engine and no libraries:** the reader and writer for the MMD model
format, the PNG decoder, the skeleton and skinning, the OpenGL renderer, the rigid-body physics and the
motion system. The model is compiled into the program, so `Robin.exe` is all there is.

[中文说明](#中文说明)

## Try it

1. Download **Robin-win64.zip** from [Releases](../../releases/latest) and unzip it.
2. Double-click `Robin.exe`.
3. If Windows says "Windows protected your PC", click **More info**, then **Run anyway**. The program
   isn't signed.

You need Windows 10 or 11 (64-bit) and graphics with OpenGL 3.3. On a slow GPU the program lowers its own
picture quality to keep her moving smoothly. It installs nothing, doesn't use the internet, and writes
nothing except the screenshots you take.

## Controls

Press **F1** in the window to see these.

| Mouse | |
|---|---|
| Left drag | turn the camera around her |
| Right drag | move the camera |
| Wheel | closer or farther |

| Key | Robin | Key | Robin |
|---|---|---|---|
| Space | hop | J | jump |
| T | twirl | Q | quick turn |
| B | look back | W | wave |
| V | wink and peace sign | C | hands to her cheeks |
| U | arm up | I | lean in |
| X | a surprise | D | she picks her own moves (on/off) |

| Key | View |
|---|---|
| 1 to 8 | camera presets |
| E / G / H | outlines / floor / shadow |
| P | screenshot, saved next to `Robin.exe` |
| Esc | quit |

## How it works

- **The model as C.** `robin_c/tools/pmxgen.c` reads the model folder (4 PMX models, 12 textures) and
  writes it out as C source: typed `const` structs, about 95 MB. To prove nothing is lost,
  `pmx_verify` links only that generated C, writes all 16 files back out, and compares each with the
  original byte for byte. The generated C isn't committed; the build makes it.
- **Drawing.** An OpenGL 3.3 core renderer in MMD's style: toon shading, outlines, a ground shadow,
  and 3×3 supersampling. The C loads every GL function itself.
- **Physics.** The body's 973 rigid bodies and 1,395 joints run at 120 steps a second in a rigid-body
  engine ported to C from parts of Bullet Physics 2.75.
- **Motion.** Layers, from the bottom: random streams, springs and minimum-jerk moves; breathing,
  balance, gaze and blinks; expressions, actions and a director that picks them; and her body, with
  two-bone IK for arms and legs, ballistic jumps, and hands that rest on her without sinking in. The
  same seed gives the same motion bit for bit.
- **Checked against Blender.** `robin_oracle/` poses the same model in Blender with mmd_tools and
  compares the C skeleton and physics with it. `robin_c/tests/` holds the headless self-tests.

The engineering notes are in [`robin_c/README.md`](robin_c/README.md). The model-to-C pipeline is
explained in Chinese in [`PMX转C流程说明.md`](PMX转C流程说明.md), and who Robin is, as the motion code
reads it, is in [`robin_persona/ROBIN_PERSONA.md`](robin_persona/ROBIN_PERSONA.md).

## Build from source

You need Visual Studio 2022 with the x64 C compiler. Nothing else. In `robin_c\`:

```
build_view.bat     builds everything and runs the headless self-tests (about 2.5 minutes)
package.bat        the same, then build\dist\Robin-win64.zip
```

The viewer is then `robin_c\build\view\robin_view.exe`; `robin_view --help` lists its options. Only
MSVC on Windows has been tried.

## Credits and terms

- Robin (知更鸟) is a character from *Honkai: Star Rail*, © miHoYo.
- The MMD model was edited by **杏子酱Kyouko** and is shared here with the editor's permission. Its
  terms still apply to you: don't redistribute the model, don't use it commercially, don't use it for
  R-18, extreme religious, gory or grotesque work or to attack anyone, and don't use it to train AI
  or in an AI dataset. The full terms are in [`NOTICES.txt`](NOTICES.txt).
- Parts of the physics are ported from Bullet Physics 2.75 (zlib licence): see `NOTICES.txt`.
- The program's own C code: all rights reserved. You may download Robin, run it, read the source, and
  share the release zip unchanged and free of charge. You may not reuse the code in other work, and
  Robin is not to be sold.

## 中文说明

《崩坏：星穹铁道》的知更鸟站在你桌面上的一个窗口里。她会呼吸，随着节拍轻轻律动，眨眼，变换表情；你把镜头移到
哪里，她的目光就跟到哪里。每隔几秒，她还会自己做点什么：小跳、转圈、挥手、眨眼比耶……头发、裙摆和飘带都由
物理模拟驱动，你也可以按键让她做动作。

没有任何预先做好的关键帧动画，每一个动作都是运行时实时算出来的。全部用纯 C 语言编写，没有游戏引擎，也没有任何
第三方库：MMD 模型文件的读写、PNG 解码、骨骼与蒙皮、OpenGL 渲染、刚体物理和动作系统，全都是自己写的。

**试玩：** 在 [Releases](../../releases/latest) 下载 **Robin-win64.zip**，解压后双击 `Robin.exe`。如果
Windows 提示"Windows 已保护你的电脑"，点"更多信息"，再点"仍要运行"。需要 Windows 10 或 11（64 位）和支持
OpenGL 3.3 的显卡。在窗口里按 **F1** 查看操作说明。

**致谢与规约：** 知更鸟版权归 miHoYo（米哈游）所有。MMD 模型由 **杏子酱Kyouko** 改造，经模型改造者许可在此分享；
模型的使用规约对你同样有效：禁止二次分发模型、禁止商用、禁止用于 18 禁、极端宗教、血腥猎奇或人身攻击等作品、
禁止用于 AI 训练或生成式 AI 数据集。全文见 [`NOTICES.txt`](NOTICES.txt)。程序本身的 C 代码保留所有权利：可以
下载、运行、阅读源代码，也可以原样免费分享发布的压缩包；但不能把代码用在其他作品里，也不能出售。
