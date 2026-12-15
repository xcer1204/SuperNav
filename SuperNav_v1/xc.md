终端一：启动 SuperNav Web Viewer
cd /home/ubuntu/SuperNav/SuperNav_v1

export SUPERNAV_LIVE_DIR=/home/ubuntu/SuperNav/SuperNav_v1/data/nav_artifacts/live
export SUPERNAV_LIVE_FPS=5

PYTHONPATH=src \
/home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav web \
  --live-dir "$SUPERNAV_LIVE_DIR" \
  --runs-root /home/ubuntu/SuperNav/SuperNav_v1/data/runs
然后浏览器打开：

http://127.0.0.1:8765

先保持这个终端运行。

终端二：启动 Isaac Sim 官方窗口并执行任务
cd /home/ubuntu/SuperNav/SuperNav_v1

export SUPERNAV_LIVE_DIR=/home/ubuntu/SuperNav/SuperNav_v1/data/nav_artifacts/live
export SUPERNAV_ISAAC_HEADLESS=0

bash scripts/find_mcdonalds.sh
