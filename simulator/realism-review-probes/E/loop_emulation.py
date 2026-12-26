# Probe E12 (emulation, not a run of the Windows program): the timing logic of run() in simulator/src/main.cpp
# and of Flight::advance, copied by hand:
#   each frame:  seconds = min(0.05, wall time since the last frame);  sticks are read once;
#                Flight::set_channels(sticks); Flight::advance(seconds)
#   in advance:  the radio frame goes out when now_ms % 20 == 0, the supervisor runs when now_ms % 5 == 0
# A stick movement at a random wall time is followed until it changes the servo command, in simulated time.
# The picture is assumed to appear `display_ms` after the frame started (not measurable here).
import random, statistics
random.seed(1)
def run(fps, moves=20000):
    frame = 1000.0 / fps
    advance = min(50.0, frame)             # simulated ms per frame
    rate = advance / frame                 # simulated seconds per real second
    delays_sim, delays_wall = [], []
    for _ in range(moves):
        phase_wall = random.uniform(0, frame)       # the stick moves this long after a frame started
        sim_at_frame_start = random.uniform(0, 20)  # position of the simulated clock within the 20 ms radio period (ms)
        # The stick is read at the start of the next frame (wall time frame - phase later) and applied to the
        # whole simulated interval that this frame advances: (sim0, sim0 + advance], which began before the stick moved.
        # So the new position can take effect at a simulated time earlier than the movement: a negative delay.
        waited_wall = frame - phase_wall
        sim0 = sim_at_frame_start                   # the next frame advances the simulation from here by `advance`
        # frames follow each other until an interval contains a radio instant (a multiple of 20 ms)
        frames_needed = 0
        while True:
            lo, hi = sim0 + frames_needed * advance, sim0 + (frames_needed + 1) * advance
            first = (int(lo // 20) + 1) * 20.0      # first radio instant strictly after lo
            if first <= hi + 1e-9:
                break
            frames_needed += 1
        # Simulated time that corresponds to the stick movement itself: the simulated clock runs `rate` times real time.
        sim_at_move = sim_at_frame_start + advance * (phase_wall / frame)
        delays_sim.append(first - sim_at_move)
        # Wall time until the frame that contains the radio instant has been computed (start of that frame).
        delays_wall.append(waited_wall + frames_needed * frame)
    return rate, statistics.mean(delays_sim), min(delays_sim), max(delays_sim), statistics.mean(delays_wall), max(delays_wall)
print("frames/s  simulated s per real s  stick -> servo command, simulated ms: mean (min .. max)   wall ms until the frame holding the new command starts: mean (max)")
for fps in (240, 144, 60, 30, 20, 15, 10, 5):
    rate, m, lo, hi, w, wmax = run(fps)
    print(f"  {fps:5d}      {rate:5.2f}                  {m:6.1f} ({lo:6.1f} .. {hi:5.1f})                              {w:6.1f} ({wmax:6.1f})")
