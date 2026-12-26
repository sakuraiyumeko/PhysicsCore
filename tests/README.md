# pcore 验证脚本

这两个程序不参与 CMake 构建（CMake 只 glob `sdk/`、`base/`、`plugins/`），
直接用 gcc 编译即可，编译时会把 sdk 源码一起编进去，不需要 DLL。

在仓库根目录执行：

```bash
gcc -std=c11 -O2 tests/pcore_shape_probe.c sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/probe.exe && ./build/probe.exe
gcc -std=c11 -O2 tests/pcore_gjk_sat_fuzz.c  sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/fuzz.exe  && ./build/fuzz.exe
gcc -std=c11 -O2 tests/pcore_scene_smoke.c  sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/smoke.exe && ./build/smoke.exe
gcc -std=c11 -O2 tests/pcore_gravity.c      sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/grav.exe  && ./build/grav.exe
gcc -std=c11 -O2 tests/pcore_integrator.c   sdk/pcore/*.c -Iinclude -Isdk/pcore -lm -o build/inter.exe && ./build/inter.exe
```

- `pcore_shape_probe.c`：凸包 / 复合形状的端到端行为断言（静止高度、解析惯量、
  射线命中点、球体重叠、形状引用计数与释放）。全绿时退出码 0。
- `pcore_gjk_sat_fuzz.c`：拿 OBB-OBB SAT 当参照，4000 组随机姿态对拍 GJK/EPA，
  统计漏报、误报、穿透深度与法线夹角。
- `pcore_gravity.c`：平方反比引力的直接量验证（圆轨道半径漂移与周期、Kepler 第三定律、
  椭圆近/远地点、八字三体解是否闭合、softening 是否防 NaN、引力场里不会睡着）。
- `pcore_integrator.c`：积分器专项（自由落体与解析抛物线、恒外力 x=½at²、阻力终端速度、
  三轴力比一致性、算子分裂下的一阶耦合是否等于解析预测）。
- `pcore_scene_smoke.c`：demo 里 `[6]` 凸包斜坡与 `[7]` 复合体两个场景的无头版，
  外加渲染部件数据（顶点/棱/复合拆分/裸形体尺寸）与形状槽位回收。

新增形状类型或改动碰撞分发时，两个都要跑。
