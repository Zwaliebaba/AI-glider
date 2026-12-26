#!/bin/sh
# Stock tests of the repository against model variants, one after the other (single core).
./run_variant.sh lattice KN_USE_G=1 KN_CLB_PLANAR=1 KN_CLMAX_SCALE=1.15 KN_TAIL_INC_50=-1.216 KN_TAIL_INC_ES=-0.787
./run_variant.sh flap KN_FLAP_CLMAX=0.6
./run_variant.sh stallwide KN_STALL_WIDTH_DEG=12
./run_variant.sh flapstall KN_FLAP_CLMAX=0.6 KN_STALL_WIDTH_DEG=12
./run_variant.sh thrustz10 KN_THRUST_Z=0.10 KN_APPLY=2
./run_variant.sh thrustz05 KN_THRUST_Z=0.05 KN_APPLY=2
./run_variant.sh torque KN_TORQUE_PER_THRUST=0.008 KN_APPLY=1
./run_variant.sh downwash KN_DOWNWASH_SCALE=0.72 KN_TAIL_INC_50=-1.573 KN_TAIL_INC_ES=-1.007
./run_variant.sh battlow KN_STATIC_THRUST_SCALE=0.65 KN_ZERO_SPEED_SCALE=0.81
./run_variant.sh cmstall KN_CM_STALL=0.15
./run_variant.sh tailq KN_TAIL_Q=0.8 KN_TAIL_INC_50=-0.242 KN_TAIL_INC_ES=-0.099
./run_variant.sh propdrag KN_PROP_DRAG_AREA=0.0008 KN_APPLY=1
./run_variant.sh kextra KN_WING_K_EXTRA=0.02
echo BATCH1 DONE
