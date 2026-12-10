#!/usr/bin/env bash
# Score a LeGO-LOAM run on a KITTI sequence with evo (APE and RPE).
#
# Usage: eval_kitti.sh <result.bag|result.tum> <gt.tum> <out_dir> [topic]
#   result.bag  from: rosbag record -O result.bag /integrated_to_init /aft_mapped_to_init
#   result.tum  or a LeGO-LOAM pose file in TUM format, e.g. trajectory_keyframes.tum
#               (loop-closed keyframes saved on shutdown); topic is then ignored
#   gt.tum      from: kitti_to_bag.py ... --poses NN.txt --gt gt_NN.tum
#   topic       default /integrated_to_init
#
# Writes into out_dir: the estimate as TUM, evo results (.zip), plots (.pdf) and summary.txt.
# Runs wherever evo is installed (in the container, or on the Mac with `pip install evo`).
set -euo pipefail

RESULT=$(cd "$(dirname "$1")" && pwd)/$(basename "$1")
GT=$(cd "$(dirname "$2")" && pwd)/$(basename "$2")
OUT=$3
TOPIC=${4:-/integrated_to_init}
DELTA=${RPE_DELTA:-100}   # RPE window in metres (override: RPE_DELTA=50 eval_kitti.sh ...)
if [[ $RESULT == *.tum ]]; then NAME=$(basename "$RESULT" .tum); else NAME=$(basename "$TOPIC"); fi
export MPLBACKEND=Agg
# evo picks its plot backend from its own config, not MPLBACKEND; Agg = save files, no window
evo_config set plot_backend Agg >/dev/null

mkdir -p "$OUT"
cd "$OUT"
rm -f ./*.tum ./*.zip ./*.pdf summary.txt   # evo stops on its "overwrite?" prompt otherwise

if [[ $RESULT == *.tum ]]; then
  [[ $RESULT -ef $NAME.tum ]] || cp "$RESULT" "$NAME.tum"
else
  evo_traj bag "$RESULT" "$TOPIC" --save_as_tum
fi
# LeGO-LOAM's body frame is KITTI's camera frame turned 180 deg about z (x and y point the
# other way). Turn the estimate's orientation back: q_fixed = q * Rz(180).
awk '{printf "%s %s %s %s %.9f %.9f %.9f %.9f\n",$1,$2,$3,$4,$6,-$5,$8,-$7}' \
    "$NAME.tum" > "${NAME}_fixed.tum"
EST="${NAME}_fixed.tum"

{
  echo "== $RESULT  ($NAME)  vs  $GT"
  evo_traj tum "$EST" --ref "$GT"
  echo; echo "== APE translation (m), SE(3) aligned"
  evo_ape tum "$GT" "$EST" --align -r trans_part --save_results ape_trans.zip \
      --plot_mode xz --save_plot ape_trans.pdf
  echo; echo "== APE rotation (deg)"
  evo_ape tum "$GT" "$EST" --align -r angle_deg --save_results ape_rot.zip
  echo; echo "== RPE translation per $DELTA m (m) -> divide by $DELTA for drift fraction"
  evo_rpe tum "$GT" "$EST" --align -r trans_part --delta "$DELTA" --delta_unit m --all_pairs \
      --save_results rpe_trans.zip
  echo; echo "== RPE rotation per $DELTA m (deg)"
  evo_rpe tum "$GT" "$EST" --align -r angle_deg --delta "$DELTA" --delta_unit m --all_pairs \
      --save_results rpe_rot.zip
} 2>&1 | tee summary.txt

evo_traj tum "$EST" --ref "$GT" --align --plot_mode xz --save_plot traj.pdf >/dev/null
echo "wrote $OUT/summary.txt, ape_trans.pdf, traj.pdf and the .zip results"
