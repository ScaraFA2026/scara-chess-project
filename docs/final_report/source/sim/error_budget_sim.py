"""Conditional SCARA tolerance study. Run with Python, NumPy and Matplotlib."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUTPUT = Path(__file__).resolve().parents[1] / "assets"
L0 = L1 = 250.0
JOINT_BOUND = np.deg2rad(0.10)
RESIDUAL_BOUNDS = (0.500, 1.000, 0.100)
SEED = 445
SAMPLES_PER_SQUARE = 10000

def forward(theta0, theta1):
    return np.stack((L0*np.cos(theta0) + L1*np.cos(theta0+theta1),
                     L0*np.sin(theta0) + L1*np.sin(theta0+theta1)), axis=-1)

def disk_errors(rng, bound, count):
    angle = rng.uniform(0, 2*np.pi, count)
    radius = bound*np.sqrt(rng.uniform(0, 1, count))
    return np.column_stack((radius*np.cos(angle), radius*np.sin(angle)))

def run():
    OUTPUT.mkdir(exist_ok=True)
    rng = np.random.default_rng(SEED)
    # Illustrative board placement, not a measured camera-to-arm transform.
    # 31.75 mm pitch, x from 180 to 402.25 mm, y from -111.125 to 111.125 mm.
    xs = 180 + 31.75*np.arange(8)
    ys = 31.75*(np.arange(8)-3.5)
    p95 = np.zeros((8, 8))
    means = np.zeros_like(p95)
    maxima = np.zeros_like(p95)
    groups = {"Near": [], "Center": [], "Far": []}
    for row, y in enumerate(ys):
        for col, x in enumerate(xs):
            theta1 = np.arccos((x*x+y*y-L0*L0-L1*L1)/(2*L0*L1))
            theta0 = np.arctan2(y,x)-np.arctan2(L1*np.sin(theta1),L0+L1*np.cos(theta1))
            delta = rng.uniform(-JOINT_BOUND,JOINT_BOUND,(SAMPLES_PER_SQUARE,2))
            error = forward(theta0+delta[:,0],theta1+delta[:,1])-np.array([x,y])
            for bound in RESIDUAL_BOUNDS:
                error += disk_errors(rng,bound,SAMPLES_PER_SQUARE)
            radial = np.linalg.norm(error,axis=1)
            means[row,col], p95[row,col], maxima[row,col] = radial.mean(),np.percentile(radial,95),radial.max()
            if col in (0,1): groups["Near"].extend(radial)
            if col in (3,4): groups["Center"].extend(radial)
            if col in (6,7): groups["Far"].extend(radial)
    analytic_bound = (L0+L1)*JOINT_BOUND + L1*JOINT_BOUND + sum(RESIDUAL_BOUNDS)
    assert maxima.max() <= analytic_bound
    peak = np.unravel_index(np.argmax(p95),p95.shape)
    result = {
        "seed":SEED, "samples_per_square":SAMPLES_PER_SQUARE,
        "total_samples":64*SAMPLES_PER_SQUARE,
        "board_assumption":"x=180+31.75*column mm, y=31.75*(row-3.5) mm",
        "joint_error_model":"Independent uniform errors in +/-0.10 degrees",
        "other_error_model":"Independent uniform-area disks with radial bounds 0.5, 1.0, 0.1 mm",
        "analytic_bound_mm":analytic_bound,"largest_sample_mm":float(maxima.max()),
        "highest_p95_mm":float(p95.max()),"peak_row_column":list(map(int,peak)),
        "groups":{k:{"mean_mm":float(np.mean(v)),"p95_mm":float(np.percentile(v,95))} for k,v in groups.items()}
    }
    (OUTPUT/"error_budget_summary.json").write_text(json.dumps(result,indent=2)+"\n")
    plt.rcParams.update({"font.family":"DejaVu Sans","font.size":10})
    fig, axes = plt.subplots(1,2,figsize=(9,3.1),layout="constrained")
    image = axes[0].imshow(p95,origin="lower",extent=[-.5,7.5,-.5,7.5],cmap="viridis")
    axes[0].set(xlabel="Column (increasing reach)",ylabel="Row",title="95th-percentile radial error (mm)")
    fig.colorbar(image,ax=axes[0],label="mm")
    for name,values in groups.items():
        axes[1].hist(values,bins=np.linspace(0,3,75),histtype="step",density=True,label=name,linewidth=1.5)
    axes[1].axvline(3,color="#ad3434",linestyle="--",label="3.0 mm requirement")
    axes[1].set(xlabel="Radial error (mm)",ylabel="Probability density",title="Conditional tolerance model")
    axes[1].legend(fontsize=8)
    fig.savefig(OUTPUT/"error_budget.png",dpi=220)
    plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__ == "__main__":
    run()
