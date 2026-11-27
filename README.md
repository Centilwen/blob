# blob：桌面软体球

一个趴在 Windows 桌面上的软体球，可以抓、甩、捏、撞，会笑，还会随着形变变声。

整个程序在一个 [main.cpp](main.cpp) 里。软体是二维有限元（三角形单元 + Neo-Hookean 材料）实时算出来的。

## 玩法

| 操作 | 效果 |
|---|---|
| 运行 `blob.exe` | 出现一个球 |
| 开着时再运行一次 | 多一个球，球之间会碰撞；能开几个由电脑性能决定，装不下时现有的球摆出质疑脸 |
| 拖动 | 点哪抓哪，可以甩出去；任务栏在底部时是个跳床 |
| 用力按进墙角 | 声音变尖（小孩音） |
| 抓着来回猛甩 | 声音变低（水牛音） |
| 拿一个球压另一个 | 被压的球尖叫一声 |
| 猛撞 | 笑出来，附近的球可能跟着笑 |
| 点一下任意球后按 `Esc` | 全部关掉 |
| `Alt+F4` | 只关当前这个球 |

球的大小按屏幕高度缩放，中途换分辨率会自动跟上。鼠标不在球上时，点击会穿过窗口。

## 编译

需要 Windows、Visual Studio（含 C++ 桌面开发和 CMake）、[vcpkg](https://github.com/microsoft/vcpkg)。

```powershell
vcpkg install glfw3:x64-windows-static glm:x64-windows-static
cmake -B build -DCMAKE_TOOLCHAIN_FILE="<vcpkg 目录>/scripts/buildsystems/vcpkg.cmake" -DVCPKG_TARGET_TRIPLET=x64-windows-static
cmake --build build --config Release
```

生成的 `blob.exe` 在 `build` 或 `build/Release` 里。图片、声音和运行库都编在里面，拷这一个文件就能运行。

换表情图或笑声：替换 `assets` 里的同名文件后重新编译。表情图是方图，球显示它内切圆的部分。

## 调参数

手感、声音、性能相关的数值都在 `main.cpp` 开头的 `cfg` 里，每项有注释。

## 验证程序

`tests` 里是开发时用的验证程序，默认不编译。配置时加 `-DBLOB_TESTS=ON`，然后运行 `test_<名字>.exe`。

| 名字 | 内容 | 弹窗口 |
|---|---|---|
| `regress` | 单球轨迹逐位回归 | 否 |
| `physics` | 多球对撞、叠放、耗时；加参数 `long` 跑长时间乱拖（结果看输出） | 否 |
| `adapt` | 换网格密度、被压变声 | 否 |
| `audio` | 声音调度、传染、限幅 | 否 |
| `face` | 表情切换 | 否 |
| `windows` | 多窗口、点击穿透、拖拽、关闭 | 是 |
| `scale` | 各分辨率下的大小和对齐 | 是 |
| `screen` | 换分辨率、球数上限（受电脑忙闲影响） | 是 |
| `compose` | 半透明球边在桌面上的合成 | 是 |

## 第三方内容

- 代码依赖：[GLFW](https://www.glfw.org/)、[GLM](https://github.com/g-truc/glm)、[GLAD](https://glad.dav1d.de/)（`glad/`）、[stb_image](https://github.com/nothings/stb)、[miniaudio](https://miniaud.io/)，各自按其许可证使用。
- `assets` 里的表情图片（奶龙形象）和笑声音频版权归原权利人所有，这里仅作个人娱乐项目使用。
