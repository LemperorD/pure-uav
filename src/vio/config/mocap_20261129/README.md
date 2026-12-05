# 2026-11-29 Gemini 640×480 动捕回放

候选配置沿用 7 米深度回退基线的相机标定、IMU 白噪声和固定时延。对于通过多视角一致性检查的特征，MSCKF 将锚点逆深度作为观测，与像素残差一起白化，再消去特征位置。深度观测对位移尺度形成约束。`up_msckf_depth_relative_sigma: 0.0` 关闭该观测，保留深度初始化和回退行为。

## 同步和结果

从录制的陀螺仪和动捕四元数估计两组角速度的时间偏移。完整录制的自动搜索结果是 `t_mocap = t_imu − 4.510 s`，角速度相关系数 0.890。快速转动的尾段独立搜索得到约 −4.525 s。相机–IMU 标定时延 −22.3 ms 是估计器内部参数，与这个跨系统对齐偏移属于两个时基。

以下使用 793 个共同采样点。两条 VIO 轨迹均先转换水平坐标手性，再用二维旋转和平移对齐到动捕，保留米制尺度。

| 指标 | 7 米回退基线 | 7 米回退与 MSCKF 深度观测 |
| --- | ---: | ---: |
| 全段水平位置 RMS | 0.824 m | 0.197 m |
| 连续 3 秒窗口的水平位移 RMS | 0.674 m | 0.167 m |
| 尾段 3 秒水平位移向量误差 | 2.448 m | 0.124 m |
| 最后一帧有效动捕处的水平误差 | 3.968 m | 0.363 m |
| 可发布位姿 | 2,416 | 2,416 |
| 最长发布间隔 | 0.068 s | 0.068 s |

尾段窗口从动捕时钟 21:39:36.773 开始。动捕净位移为 2.056 m，基线估计 4.483 m，候选估计 1.932 m。时间偏移前后改动 50 ms 时，候选全段 RMS 均约 0.20 m。候选重复回放的全量和可发布轨迹逐字节一致。另一组录制的两版均生成 3,696 帧可发布位姿，最长发布间隔均为 0.733 s。该组缺少对应动捕，位置精度仍待独立验证。

## 复现

从仓库根目录运行。将 `rec` 和 `mocap` 改为本机对应的数据路径。

```bash
cmake -S src/vio -B build/vio -DPURE_VIO_BUILD_LIVE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/vio -j4 --target vio_offline test_msckf_depth_update
ctest --test-dir build/vio --output-on-failure -R '^msckf_depth_update$'

rec='/home/kxy/桌面/out/rec_20261129_133821'
mocap='/home/kxy/桌面/odom_20261129_213319.jsonl'
profile='src/vio/config/mocap_20261129'
result='out/mocap-refine'
mkdir -p "$result"/{baseline,candidate}
cp "$profile"/*.yaml "$result/baseline/"
sed -i 's/^up_msckf_depth_relative_sigma:.*/up_msckf_depth_relative_sigma: 0.0/' \
  "$result/baseline/estimator_config.yaml"
for run in baseline candidate; do
  run_profile="$profile"
  if [[ "$run" == baseline ]]; then run_profile="$result/baseline"; fi
  build/vio/bin/vio_offline --dataset "$rec" --config-dir "$run_profile" \
    --init-threads 1 --use-depth-init --no-online-timeoffset \
    --zupt-off-window 3.35 81.36 --quiet \
    --csv-out "$result/$run/pose.csv" --tum-out "$result/$run/all.tum" \
    --raw-tum-out "$result/$run/raw.tum" --safe-tum-out "$result/$run/safe.tum" \
    > "$result/$run/run.log" 2>&1
done
python3 scripts/eval_vio_mocap.py --imu "$rec/imu.csv" --mocap "$mocap" \
  --tail-start-mocap 1795959576.773 \
  --estimate '7 m baseline' "$result/baseline/all.tum" "$result/baseline/safe.tum" \
  --estimate 'Depth fusion' "$result/candidate/all.tum" "$result/candidate/safe.tum" \
  --plot "$result/horizontal.png"
```
