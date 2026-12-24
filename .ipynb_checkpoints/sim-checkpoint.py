from datetime import datetime, timedelta
import numpy as np
from stonesoup.models.transition.linear import (
    CombinedLinearGaussianTransitionModel, ConstantVelocity)
from stonesoup.types.groundtruth import GroundTruthPath, GroundTruthState
from stonesoup.models.measurement.linear import LinearGaussian
from stonesoup.types.detection import TrueDetection, Clutter

start = datetime.now()

def make_truths(nudge, steps=20, seed=1):
    np.random.seed(seed)
    # CombinedLinearGaussianTransitionModel
    #   - Combined:        2 `ConstantVelocity` models (x and y)
    #   - Gaussian:        Bell-curve nudges
    #   - TransitionModel: Rule for how target moves from one moment to the next
    motion = CombinedLinearGaussianTransitionModel(
        [ConstantVelocity(nudge), ConstantVelocity(nudge)])
    
    starts = [[0, 1, 0, 1], [0, 1, 20, -1], [20, -1, 0, 1], [20, -1, 20, -1]]
    truths = []
    
    for s in starts:
        path = GroundTruthPath([GroundTruthState(s, timestamp=start)])
        for k in range(1, steps + 1):
            nxt = motion.function(path[-1], noise=True,
                                  time_interval=timedelta(seconds=1))
            path.append(GroundTruthState(nxt, timestamp=start + timedelta(seconds=k)))
        truths.append(path)
        
    return truths

# The sensor reports position only (x and y), not speed,
# with about 1 unit of error in each direction.
sensor = LinearGaussian(ndim_state=4, mapping=(0, 2),
                        noise_covar=np.diag([1.0, 1.0]))

def make_detections(truths, p_detect=0.9, clutter_per_step=2,
                    area=(-10, 30), seed=100):
    np.random.seed(seed)
    scans = []
    for i in range(len(truths[0])):
        t = truths[0][i].timestamp
        dets = set()
        for path in truths:
            if np.random.rand() < p_detect:      # 90% chance it's seen
                z = sensor.function(path[i], noise=True)
                dets.add(TrueDetection(z, timestamp=t,
                         measurement_model=sensor, groundtruth_path=path))
        for _ in range(np.random.poisson(clutter_per_step)):  # false alarms
            x, y = np.random.uniform(*area, size=2)
            dets.add(Clutter(np.array([[x], [y]]), timestamp=t,
                             measurement_model=sensor))
        scans.append((t, dets))
    return scans
