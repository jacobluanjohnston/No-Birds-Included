from datetime import datetime, timedelta
import numpy as np
import matplotlib.pyplot as plt
from stonesoup.models.transition.linear import (
    CombinedLinearGaussianTransitionModel, ConstantVelocity)
from stonesoup.types.groundtruth import GroundTruthPath, GroundTruthState

np.random.seed(1)
start = datetime.now()
NUDGE = 0.05

# Each target moves at a steady speed, with small random nudges.
# State is [x, x_speed, y, y_speed].
# This is the same model the Kalman filter will use later to predict where a target goes next.
motion = CombinedLinearGaussianTransitionModel(
    [ConstantVelocity(NUDGE), ConstantVelocity(NUDGE)])
# List 4 targets beginning at the 4 corners of a 20x20 area, each heading inward.
# They cross in the middle, which is the hard case for a tracker.
starts = [[0, 1, 0, 1], [0, 1, 20, -1], [20, -1, 0, 1], [20, -1, 20, -1]]
truths = []

for s in starts:
    # For each target, make a GroundTruthPath object (a list of states and times)
    path = GroundTruthPath([GroundTruthState(s, timestamp=start)])

    # Then, 20 times it asks the model, "where is this target 1 second later?"
    # `motion.function(..., noise=True)` takes that state and returns
    # the next state 1 second later.
    for k in range(1, 21):
        nxt = motion.function(path[-1], noise=True, # noise=True adds the random nudge/wobble
                              time_interval=timedelta(seconds=1))
        path.append(GroundTruthState(nxt, timestamp=start + timedelta(seconds=k)))
    truths.append(path)

# The plot pulls out x (index 0) and y (index 2) from every state, draws one
# line per target, and saves `truth.png`.
for p in truths:
    plt.plot([s.state_vector[0] for s in p], [s.state_vector[2] for s in p])

plt.title("Ground truth")
plt.savefig("truth.png")
print("Saved truth.png with", len(truths), "targets")