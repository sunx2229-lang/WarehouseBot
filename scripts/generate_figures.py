
from pathlib import Path
import subprocess
import re

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs/images"

OUT.mkdir(parents=True, exist_ok=True)


def render_graph(name, content):

    source = OUT / f"{name}.dot"
    target = OUT / f"{name}.svg"

    source.write_text(content)

    subprocess.run(
        ["dot", "-Tsvg", str(source), "-o", str(target)],
        check=True
    )

    print(f"PASS: {target.name}")


# =====================================
# Figure 1: System Architecture
# =====================================

render_graph("system_architecture", r'''
digraph WarehouseBot {

    graph [
        rankdir=TB,
        bgcolor="white",
        pad=0.35,
        nodesep=0.45,
        ranksep=0.55,
        fontname="DejaVu Sans",
        label="WarehouseBot | ROS 2 Software Architecture",
        fontsize=22,
        labelloc=t
    ];

    node [
        shape=box,
        style="rounded,filled",
        fontname="DejaVu Sans",
        fontsize=11,
        color="#94A3B8",
        margin="0.22,0.15"
    ];

    edge [
        color="#64748B",
        fontname="DejaVu Sans",
        fontsize=9,
        arrowsize=0.7
    ];

    dashboard [
        label="Delivery Dashboard\nPython / Tkinter",
        fillcolor="#DBEAFE"
    ];

    manager [
        label="Delivery Manager\nFSM / FIFO / Recovery",
        fillcolor="#DBEAFE"
    ];

    navigator [
        label="Nav2 BT Navigator",
        fillcolor="#E2E8F0"
    ];

    planner [
        label="Indexed-JPS\nCustom Global Planner",
        fillcolor="#D1FAE5",
        color="#059669",
        penwidth=2
    ];

    costmap [
        label="Global Costmap\nBinary Map / Index Cache",
        fillcolor="#D1FAE5"
    ];

    dwb [
        label="DWB Local Controller",
        fillcolor="#E2E8F0"
    ];

    smoother [
        label="Velocity Smoother",
        fillcolor="#E2E8F0"
    ];

    control [
        label="Differential Drive Controller\nC++17 / Watchdog",
        fillcolor="#DBEAFE"
    ];

    gazebo [
        label="Gazebo Fortress\nURDF / Robot Physics",
        fillcolor="#F1F5F9"
    ];

    lidar [
        label="LiDAR",
        fillcolor="#FEF3C7"
    ];

    wheel [
        label="Wheel Odometry",
        fillcolor="#FEF3C7"
    ];

    imu [
        label="IMU Processing",
        fillcolor="#FEF3C7"
    ];

    ekf [
        label="EKF Localization",
        fillcolor="#EDE9FE"
    ];

    amcl [
        label="AMCL",
        fillcolor="#EDE9FE"
    ];

    map [
        label="Map Server\nSaved SLAM Map",
        fillcolor="#EDE9FE"
    ];

    dashboard -> manager [
        dir=both,
        label="Tasks / Status"
    ];

    manager -> navigator [
        dir=both,
        label="NavigateToPose"
    ];

    navigator -> planner;
    navigator -> dwb;
    costmap -> planner;

    planner -> dwb [
        label="Global Path"
    ];

    dwb -> smoother;
    smoother -> control [
        label="/cmd_vel"
    ];

    control -> gazebo [
        label="Wheel Commands"
    ];

    gazebo -> lidar;
    gazebo -> wheel;
    gazebo -> imu;

    wheel -> ekf;
    imu -> ekf;

    lidar -> amcl;
    lidar -> costmap;
    lidar -> dwb [label="Local Costmap"];

    map -> amcl;
    map -> costmap;

    ekf -> amcl [label="Odometry TF"];
    ekf -> dwb [label="/odom"];
    amcl -> costmap [label="Localization TF"];

    {rank=same; lidar; wheel; imu;}
}
''')


# =====================================
# Figure 2: Indexed-JPS Mechanism
# =====================================

render_graph("jps_mechanism", r'''
digraph JPS {

    graph [
        rankdir=TB,
        bgcolor="white",
        pad=0.35,
        nodesep=0.65,
        ranksep=0.45,
        fontname="DejaVu Sans",
        label="Goal-Independent Directional Index",
        fontsize=22,
        labelloc=t
    ];

    node [
        shape=box,
        style="rounded,filled",
        fontname="DejaVu Sans",
        fontsize=11,
        color="#94A3B8",
        margin="0.25,0.15"
    ];

    edge [
        color="#64748B",
        fontname="DejaVu Sans",
        fontsize=10
    ];

    subgraph cluster_original {

        label="Original-JPS";
        color="#CBD5E1";
        style=rounded;

        a1 [label="Straight Jump Query", fillcolor="#F1F5F9"];
        a2 [label="Visit Cells Sequentially", fillcolor="#FEF3C7"];
        a3 [label="Check Goal and Forced Neighbors", fillcolor="#FEF3C7"];
        a4 [label="Return Jump Point / No Result", fillcolor="#F1F5F9"];

        a1 -> a2 -> a3 -> a4;
        a3 -> a2 [label="Continue scanning"];
    }

    subgraph cluster_indexed {

        label="Indexed-JPS";
        color="#059669";
        style=rounded;

        b1 [label="Binary Costmap", fillcolor="#F1F5F9"];
        b2 [label="Reuse / Rebuild Directional Index", fillcolor="#D1FAE5"];
        b3 [label="Straight Jump Query", fillcolor="#F1F5F9"];
        b4 [label="O(1) Index Lookup + Goal Check", fillcolor="#D1FAE5"];
        b5 [label="Return Jump Point / No Result", fillcolor="#F1F5F9"];

        b1 -> b2;
        b3 -> b4 -> b5;

        b2 -> b4 [label="4 directions"];
    }

    {rank=same; a1; b3;}
    {rank=same; a4; b5;}
}
''')


# =====================================
# Figure 3: Measured Planner Performance
# =====================================

report = (
    ROOT / "reports/regression/performance.txt"
).read_text()


def read_value(label):

    match = re.search(
        re.escape(label) + r":\s*([\d.]+)",
        report
    )

    if not match:
        raise RuntimeError(f"Missing metric: {label}")

    return float(match.group(1))


times = [
    read_value("A* median") * 1000,
    read_value("Original-JPS median") * 1000,
    read_value("Indexed-JPS median") * 1000
]

speedup_astar = read_value("Speedup vs A*")
speedup_jps = read_value("Speedup vs JPS")
reduction = read_value("Expanded reduction")

names = ["A*", "Original-JPS", "Indexed-JPS"]

colors = [
    "#4F81BD",
    "#D9A441",
    "#159A80"
]

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "svg.fonttype": "none"
})

fig, ax = plt.subplots(figsize=(8.5, 5.4))

bars = ax.bar(
    names,
    times,
    color=colors,
    width=0.53
)

ax.set_ylabel("Median search time (us)")

ax.set_title(
    "WarehouseBot | Global Planner Benchmark",
    fontsize=16,
    fontweight="bold",
    pad=20
)

ax.set_ylim(0, max(times) * 1.25)

for bar, value in zip(bars, times):

    ax.text(
        bar.get_x() + bar.get_width() / 2,
        value + max(times) * 0.035,
        f"{value:.3f}",
        ha="center",
        fontweight="bold"
    )

ax.spines[["top", "right"]].set_visible(False)

ax.grid(axis="y", alpha=0.2)

ax.set_axisbelow(True)

fig.text(
    0.5, 0.095,
    f"Paired speedup: {speedup_astar:.3f}x vs A*"
    f" | {speedup_jps:.3f}x vs JPS",
    ha="center",
    fontsize=11
)

fig.text(
    0.5, 0.055,
    f"100 paired queries | Expanded nodes reduced by {reduction:.2f}%",
    ha="center",
    fontsize=10,
    color="#64748B"
)

fig.text(
    0.5, 0.02,
    "Search only; index construction and ROS 2 overhead excluded.",
    ha="center",
    fontsize=9,
    color="#64748B"
)

fig.tight_layout(rect=[0, 0.13, 1, 1])

fig.savefig(
    OUT / "planner_performance.svg",
    bbox_inches="tight"
)

fig.savefig(
    OUT / "planner_performance.png",
    dpi=300,
    bbox_inches="tight"
)

plt.close(fig)

print("PASS: planner_performance.svg")
print("PASS: planner_performance.png")

print("ALL FIGURES GENERATED")
