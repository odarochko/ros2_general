#!/usr/bin/env bash
# Run an experiment headless and write a report: tables, plots, maps, Gazebo and RViz GIFs.
# Usage: ./report.sh localization|slam [robots] [world] [methods:=a,b] [media:=false] [keep:=true]
#   robots: comma-separated, default husky (e.g. husky,jackal,turtlebot3,simple_ugv)
#   world:  hall (default), office or warehouse
#   methods (slam): lidar,camera,camera_lidar (default); also orbslam3, dpvo
#   media:  film the first robot's runs (default true)
#   keep:   add these runs to the existing report instead of replacing it
# Output: reports/<kind>_<world>/README.md, figures/, media/, data/ (the recorded poses).
# Runs in its own Gazebo partition and ROS domain: a ./sim.sh running meanwhile is unaffected.
# Examples:
#   ./report.sh localization husky,jackal,turtlebot3,simple_ugv hall
#   ./report.sh slam husky office methods:=lidar,camera_lidar
#   ./report.sh slam husky,jackal hall methods:=orbslam3 keep:=true
set -e
cd "$(dirname "$0")"

KIND=$1
[[ "$KIND" == localization || "$KIND" == slam ]] || { sed -n 2,15p "$0" >&2; exit 1; }
shift
ROBOTS=husky WORLD=hall METHODS=lidar,camera,camera_lidar MEDIA=--media KEEP=
for arg in "$@"; do
  case "$arg" in
    methods:=*) METHODS=${arg#methods:=} ;;
    media:=false) MEDIA= ;;
    media:=*) ;;
    keep:=true) KEEP=--keep ;;
    keep:=*) ;;
    *) if [[ -f "worlds/$arg.sdf" ]]; then WORLD=$arg
       else
         for r in ${arg//,/ }; do
           [[ -f "robots/$r.sdf" ]] || { echo "Unknown robot or world '$r'." >&2; exit 1; }
         done
         ROBOTS=$arg
       fi ;;
  esac
done

OUT=reports/${KIND}_$WORLD
docker compose up -d >/dev/null
docker exec ros2_general_gazebo bash -c "source /opt/ros/jazzy/setup.bash && \
  { [[ -n '$KEEP' ]] || rm -rf $OUT; } && \
  python3 scripts/experiment.py $KIND $OUT --robots $ROBOTS --world $WORLD --methods $METHODS $MEDIA $KEEP && \
  python3 scripts/make_report.py $OUT; \
  chown -R $(id -u):$(id -g) reports"
echo "Report: $OUT/README.md"
