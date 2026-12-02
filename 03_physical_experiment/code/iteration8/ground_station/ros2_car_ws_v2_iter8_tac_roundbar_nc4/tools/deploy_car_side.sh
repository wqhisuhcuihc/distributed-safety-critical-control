#!/bin/bash
# deploy_car_side.sh — 把「固定采样周期 Δt 全局节拍版」装到六车 ~/car_side_ws_$FAM
#                      (与车上 ~/car_side_ws(原版)、~/car_side_ws_step(步长版)**三者并存**)
#
#   ⚠⚠ 本脚本**绝不碰**车上别的程序:
#        ~/car_side_ws、~/run_agentN.sh、~/car_side_ws_step、~/run_agentN_step.sh、
#        ~/run_bridgeN.sh、~/小车二代码 —— 一律只读着打印, 不删、不改、不覆盖;
#        删的只有 **本套自己的** ~/car_side_ws_$FAM 与 ~/run_agentN_$FAM.sh。
#   本步只是"把新版放上去"; 装完车还在跑原来那套, **真正切到新版**要再执行:
#        bash tools/switch_car_program.sh fixed     # 切到本版(固定周期节拍)
#        bash tools/switch_car_program.sh step      # 切步长版
#        bash tools/switch_car_program.sh orig      # 切回原版
#        bash tools/switch_car_program.sh           # 只看当前跑的是哪个
#
#   前置: bash tools/pack_car_side.sh && bash tools/gen_car_scripts.sh
#   物料: ../car_deploy_cache_$FAM/car_side_ws_$FAM.tgz + scripts/run_agentN_$FAM.sh
#   可重复执行(先清 _fixed 旧部署再放新的; 其它路径始终不参与)。
#
#   ★ 本版相对步长版只多一个 /Sync_tick 订阅: 装好后车端**必须有节拍源**才会动 ——
#     地面站 distributed_demo.launch.py 里的 tick_host 每 Δt 发一条。没有节拍 = 车一动不动
#     (不是故障, 是本版选定的失效模式: 停, 而不是盲跑)。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"
WS=$(cd "$(dirname "$0")/.." && pwd)
FAM=${FAM:-fixed}          # 车端族名: fixed=节拍版 / fixed_snap=位置快照节拍版
CACHE="$WS/../car_deploy_cache_$FAM"
TGZ=$CACHE/car_side_ws_$FAM.tgz
SC=$CACHE/scripts

[ -f "$TGZ" ] || { echo "缺少 $TGZ —— 先跑 bash tools/pack_car_side.sh"; exit 1; }
for N in 1 2 3 4 5 6; do
  [ -f "$SC/run_agent${N}_$FAM.sh" ] || { echo "缺少 $SC/run_agent${N}_$FAM.sh —— 先跑 bash tools/gen_car_scripts.sh"; exit 1; }
done

for N in 1 2 3 4 5 6; do
  IP=192.168.1.$((70 + N))
  echo "########## car$N @ $IP ##########"

  echo "-- 1) 车上现状(只读; 结束时会再打一遍核对时间戳没变)"
  timeout 30 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP "
    ls -ld ~/car_side_ws ~/run_agent$N.sh ~/run_bridge$N.sh \
           ~/car_side_ws_step ~/run_agent${N}_step.sh 2>/dev/null \
      | awk '{print \"   \"\$6\" \"\$7\" \"\$8\"   \"\$9}'
  " 2>&1 | sed 's/^/  /'

  echo "-- 2) 停掉可能还在跑的 _fixed 版 agent(其它版本/原版 agent 若在跑, 一律不动)"
  timeout 40 sshpass -e ssh -o StrictHostKeyChecking=no car$N@$IP "
    p=\$(ps -eo args | grep '[l]ib/car_agent/car_agent ' | head -1)
    case \"\$p\" in
      *car_side_ws_$FAM/install*)
        pkill -f '[d]istributed_car.launch'; sleep 1
        echo '   已停 _fixed 版 agent(其它版本/原版脚本/工作区未动)' ;;
      '') echo '   当前没有 agent 在跑' ;;
      *)  echo \"   当前跑的是别的版本, 保持不动: \$(echo \$p | cut -c1-70)\" ;;
    esac
    rm -f ~/run_agent${N}_$FAM.sh
    rm -rf ~/car_side_ws_$FAM
  " 2>&1 | sed 's/^/  /'

  echo "-- 3) 传部署包 + _fixed 启动脚本"
  timeout 150 sshpass -e scp -o StrictHostKeyChecking=no -o ConnectTimeout=10 \
    "$TGZ" "$SC/run_agent${N}_$FAM.sh" car$N@$IP:~/ 2>&1 | tail -1

  echo "-- 4) 解包 + 核对"
  timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no car$N@$IP "
    cd ~ && tar xzf $(basename $TGZ) && rm $(basename $TGZ)
    chmod +x run_agent${N}_$FAM.sh car_side_ws_$FAM/rebuild.sh
    echo \"   ~/car_side_ws_$FAM: \$(ls ~/car_side_ws_$FAM | tr '\n' ' ')\"
    echo \"   _fixed 脚本: \$(ls ~/run_agent${N}_$FAM.sh 2>/dev/null)  节拍话题: \$(grep -m1 'tick_topic:=' ~/run_agent${N}_$FAM.sh | sed 's/.*tick_topic:=[[:space:]]*//; s/[^/A-Za-z0-9_].*//')\"
    b=~/car_side_ws_$FAM/install/car_agent/lib/car_agent/car_agent
    o=~/car_side_ws/install/car_agent/lib/car_agent/car_agent
    s=~/car_side_ws_step/install/car_agent/lib/car_agent/car_agent
    echo \"   二进制指纹: _fixed 版含节拍订阅 Sync_tick \$(grep -ac Sync_tick \$b) 处(应>0)\"
    [ -f \"\$o\" ] && echo \"               原版  含 Sync_tick \$(grep -ac Sync_tick \$o) 处(应为 0, 未被改动)\"
    [ -f \"\$s\" ] && echo \"               步长版 含 Sync_tick \$(grep -ac Sync_tick \$s) 处(应为 0, 未被改动)\"
    echo \"   ★ launch 语法门(车上复核): \$(for f in ~/car_side_ws_$FAM/install/*/share/*/launch/*.py; do
            python3 -c 'import ast,sys; ast.parse(open(sys.argv[1],encoding=\"utf-8\").read())' \"\$f\" 2>/dev/null \\
              && echo -n '.' || echo -n \"✗\$f \"; done)  (应为全 '.')\"
    for f in ~/car_side_ws_$FAM/install/*/share/*/launch/*.py; do
      python3 -c 'import ast,sys; ast.parse(open(sys.argv[1],encoding=\"utf-8\").read())' \"\$f\" 2>/dev/null || \\
        echo \"   ✗✗ 这台的 launch 语法错误, agent 会起不来: \$f\"
    done
    echo '   —— 车上其它东西(应与上面第 1 步逐字相同):'
    ls -ld ~/car_side_ws ~/run_agent$N.sh ~/run_bridge$N.sh \
           ~/car_side_ws_step ~/run_agent${N}_step.sh 2>/dev/null \
      | awk '{print \"   \"\$6\" \"\$7\" \"\$8\"   \"\$9}'
  " 2>&1 | sed 's/^/  /'
  echo
done
echo "六车已装好固定周期节拍版(仍在跑原来那套)。切换: bash tools/switch_car_program.sh fixed"
echo "★ 切过去之后车动不动, 取决于地面站有没有 tick_host 在发 /Sync_tick:"
echo "     bash ~/桌面/小车修改/exp.sh 6 --fixed && bash ~/桌面/小车修改/start_demo.sh"
