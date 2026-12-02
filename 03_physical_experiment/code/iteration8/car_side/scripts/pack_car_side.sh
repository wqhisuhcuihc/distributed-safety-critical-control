#!/bin/bash
# pack_car_side.sh — 打包「固定采样周期 Δt 全局节拍版」车端工作区到
#                   ../car_deploy_cache_$FAM/car_side_ws_$FAM.tgz
#
#   ⚠ 打包出来的顶层目录是 **car_side_ws_$FAM**: 下发后与车上原有的 ~/car_side_ws(原版)
#     以及 ~/car_side_ws_step(论文步长版)**三者并存**, 谁都不动谁。跑哪套由地面站
#     `bash tools/switch_car_program.sh orig|step|fixed` 切换。
#   ⚠ 本工作区(ros2_car_ws_v2_iter4_tac_fixed)用**独立**物料目录 car_deploy_cache_$FAM,
#     与 car_deploy_cache(原版)/ car_deploy_cache_step(步长版)完全隔离。
#   ★ 本副本相对步长版的唯一区别: 车端 car_agent 多了 /Sync_tick 节拍订阅与固定周期状态机
#     (采样时刻由地面站的 tick_host 统一给出、下发推迟一拍), 算法本身一个字没改。
#     ⇒ 车端脚本里多传一个 tick_topic(默认 /Sync_tick), 地面站侧多跑一个 tick_host 节点。
#
#   内容: car_side_ws_$FAM/{src/<4 包源码>, install/<4 包预编译产物 + 顶层 setup 脚本>, rebuild.sh}
#   用法: bash tools/pack_car_side.sh   (需先 colcon build 过且 install 树无软链)
#   打包后: bash tools/deploy_car_side.sh 下发六车
# 为什么只装这 4 个包: 车端只跑 agent + 串口桥(+launch/公共头), 地面站的
#   natnet_client/ground_station/fake_mocap 不上车(见指南 §2 部署矩阵)。
# 为什么可重定位: 二进制无 RPATH(见 readelf -d), install 树无软链(未用 --symlink-install),
#   顶层 setup 脚本运行时扫描 install/ 下的包(不硬编码包清单)。
set -eu
WS=$(cd "$(dirname "$0")/.." && pwd)
FAM=${FAM:-fixed}          # 车端族名: fixed=_fixed 节拍版 / fixed_snap=位置快照节拍版(见文件头)
CACHE="$WS/../car_deploy_cache_$FAM"
mkdir -p "$CACHE"
CACHE=$(cd "$CACHE" && pwd)
PKGS="car_agent chassis_bridge car_demo_common car_demo_bringup"
SIDE_DIR=car_side_ws_$FAM         # 车上前缀: ~/$SIDE_DIR(原版是 ~/car_side_ws, 不动它)
TGZ=$CACHE/$SIDE_DIR.tgz

[ -d "$WS/install" ] || { echo "缺少 $WS/install —— 先 colcon build"; exit 1; }
for p in $PKGS; do
  [ -x "$WS/install/$p" ] || [ -d "$WS/install/$p" ] || { echo "缺少 install/$p —— 先 colcon build"; exit 1; }
  n=$(find "$WS/install/$p" -type l 2>/dev/null | wc -l)
  [ "$n" = 0 ] || { echo "install/$p 含 $n 个软链(不可重定位!)—— 用普通 colcon build 重建"; exit 1; }
done

# ★ 2026-09-19 加: launch 文件语法门 —— 这是**唯一一种"打包/下发都成功、车端一启动就死"**的故障。
#   2026-09-19 实测踩到: distributed_car.launch.py 里一个字符串跨行写坏(少了收尾引号),
#   colcon build 照过(launch 是**逐字拷进 install/** 的, 从不解析), 打包/下发/指纹核对全绿,
#   真机一按准备 ⇒ 六台 agent 全部 launch 报 SyntaxError 起不来 ⇒ 六车纹丝不动(位移 0.0 cm),
#   现象与"车坏了/桥没开闸门/没节拍"一模一样。所以在这里就地拦住。
for f in "$WS"/src/*/launch/*.py "$WS"/install/*/share/*/launch/*.py; do
  [ -e "$f" ] || continue
  if ! python3 -c "import ast,sys; ast.parse(open(sys.argv[1],encoding='utf-8').read())" "$f" 2>/dev/null; then
    echo "✗ launch 文件语法错误: $f"
    python3 -c "import ast,sys; ast.parse(open(sys.argv[1],encoding='utf-8').read())" "$f" 2>&1 | tail -3
    echo "  ⇒ 先修好再打包(改 src 后必须 colcon build --packages-select car_demo_bringup 让 install/ 跟上)"
    exit 1
  fi
done
echo "launch 语法检查: $(ls "$WS"/src/*/launch/*.py "$WS"/install/*/share/*/launch/*.py 2>/dev/null | wc -l) 个文件全过"

STAGE=$(mktemp -d)
trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/$SIDE_DIR/src" "$STAGE/$SIDE_DIR/install"
for p in $PKGS; do
  cp -a "$WS/src/$p" "$STAGE/$SIDE_DIR/src/"
  cp -a "$WS/install/$p" "$STAGE/$SIDE_DIR/install/"
done
for f in setup.bash setup.sh setup.zsh setup.ps1 local_setup.bash local_setup.sh \
         local_setup.zsh local_setup.ps1 _local_setup_util_sh.py _local_setup_util_ps1.py \
         .colcon_install_layout COLCON_IGNORE; do
  [ -e "$WS/install/$f" ] && cp -a "$WS/install/$f" "$STAGE/$SIDE_DIR/install/"
done

cat > "$STAGE/$SIDE_DIR/rebuild.sh" <<'EOF'
#!/bin/bash
# rebuild.sh — 重新编译车端工作区(仅在有 colcon/cmake/g++ 的机器上可用: car1/car2 可用)
# car3-6 无编译器, 直接使用随代码下发的 install/ 预编译产物即可, 无需本脚本。
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
echo "编译完成: 若成功, 重新 source install/setup.bash 或重启 agent 生效"
EOF
chmod +x "$STAGE/$SIDE_DIR/rebuild.sh"

tar czf "$TGZ" -C "$STAGE" "$SIDE_DIR"
echo "已打包: $TGZ ($(du -h "$TGZ" | cut -f1))"
echo "  md5: $(md5sum "$TGZ" | cut -d' ' -f1)"
echo "  顶层目录: $SIDE_DIR  ⇒ 下发后车上为 ~/$SIDE_DIR, 与 ~/car_side_ws(原版)并存"
echo "  内容概览:"
tar tzf "$TGZ" | awk -F/ '{print $1"/"$2"/"$3}' | sort -u | sed 's/^/    /'
