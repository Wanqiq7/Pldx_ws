#!/usr/bin/env bash
set -eo pipefail

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/${ROS_DISTRO}/setup.bash}"
[[ -f "${ROS_SETUP}" ]] || { echo "ROS setup not found: ${ROS_SETUP}" >&2; exit 1; }
source "${ROS_SETUP}"

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# One persistent output pair for builds, tests and runtime. Reject stale variants
# before colcon can accidentally reuse an incompatible overlay.
for output_dir in "${workspace_dir}"/build[-_0-9]* "${workspace_dir}"/install[-_0-9]*; do
    if [[ -d "$output_dir" || -L "$output_dir" ]]; then
        echo "Extra build/install output found: $output_dir" >&2
        echo "Remove extra outputs with ./clean.bash all; use only build/ and install/." >&2
        exit 1
    fi
done
colcon_path_args=(--build-base "${workspace_dir}/build" --install-base "${workspace_dir}/install")
case "${workspace_dir}" in
  *[![:ascii:]]*)
    ascii_workspace_link="/tmp/navi_minco_bit_jazzy_workspace"
    ln -sfn "${workspace_dir}" "${ascii_workspace_link}"
    cd "${ascii_workspace_link}"
    colcon_path_args=(
      --base-paths "${ascii_workspace_link}"
      # Keep build outputs persistent: --symlink-install makes install hooks
      # point into this directory, so a /tmp build tree breaks after cleanup.
      --build-base "${workspace_dir}/build"
      --install-base "${workspace_dir}/install"
    )
    ;;
  *)
    cd "${workspace_dir}"
    ;;
esac

set -u
BUILD_PROFILE="${BUILD_PROFILE:-full}"
case "$BUILD_PROFILE" in fast|ci|full) ;; *) echo "BUILD_PROFILE must be fast, ci, or full" >&2; exit 2 ;; esac

# Keep memory available for the desktop and other running ROS tools.
total_mem_kb=$(awk '/MemTotal:/ {print $2}' /proc/meminfo)
total_mem_gb=$(( total_mem_kb / 1024 / 1024 ))
MEM_RESERVE_GB=${MEM_RESERVE_GB:-6}
default_mem_limit_gb=$(( total_mem_gb - MEM_RESERVE_GB ))
if (( default_mem_limit_gb < 1 )); then
	default_mem_limit_gb=1
fi
MEM_LIMIT_GB=${MEM_LIMIT_GB:-$default_mem_limit_gb}
# Package builds can have high peak memory usage, especially during linking.
MEM_PER_WORKER_GB=${MEM_PER_WORKER_GB:-4}
MAX_PARALLEL_WORKERS=${MAX_PARALLEL_WORKERS:-2}
BUILD_JOBS_PER_PACKAGE=${BUILD_JOBS_PER_PACKAGE:-1}

if (( MEM_LIMIT_GB <= 0 || MEM_PER_WORKER_GB <= 0 || MAX_PARALLEL_WORKERS <= 0 || BUILD_JOBS_PER_PACKAGE <= 0 )); then
	echo "MEM_LIMIT_GB, MEM_PER_WORKER_GB, MAX_PARALLEL_WORKERS, and BUILD_JOBS_PER_PACKAGE must be > 0" >&2
	exit 1
fi

cpu_workers=$(nproc)
max_workers_by_mem=$(( MEM_LIMIT_GB / MEM_PER_WORKER_GB ))
if (( max_workers_by_mem < 1 )); then
	max_workers_by_mem=1
fi

parallel_workers=$cpu_workers
if (( parallel_workers > max_workers_by_mem )); then
	parallel_workers=$max_workers_by_mem
fi
if (( parallel_workers > MAX_PARALLEL_WORKERS )); then
	parallel_workers=$MAX_PARALLEL_WORKERS
fi

min_available_mb=$(( MEM_RESERVE_GB * 1024 / 2 ))
echo "[build] MEM_TOTAL_GB=${total_mem_gb}, MEM_RESERVE_GB=${MEM_RESERVE_GB}, MEM_LIMIT_GB=${MEM_LIMIT_GB}, MEM_PER_WORKER_GB=${MEM_PER_WORKER_GB}"
echo "[build] CPU_WORKERS=${cpu_workers}, MAX_PARALLEL_WORKERS=${MAX_PARALLEL_WORKERS}, PARALLEL_WORKERS=${parallel_workers}, BUILD_JOBS_PER_PACKAGE=${BUILD_JOBS_PER_PACKAGE}"

# colcon limits concurrent packages, while CMake's build tool controls jobs
# inside each package. Bound both so their product stays predictable.
export MAKEFLAGS="-j${BUILD_JOBS_PER_PACKAGE}"
export CMAKE_BUILD_PARALLEL_LEVEL="$BUILD_JOBS_PER_PACKAGE"

monitor_memory() {
	local minimum_available_mb="$1"
	while true; do
		local mem_available_kb mem_available_mb
		mem_available_kb=$(awk '/MemAvailable:/ {print $2}' /proc/meminfo)
		mem_available_mb=$(( mem_available_kb / 1024 ))

		if (( mem_available_mb < minimum_available_mb )); then
			echo "[mem] WARNING available=${mem_available_mb}MB < reserve=${minimum_available_mb}MB"
		else
			echo "[mem] available=${mem_available_mb}MB, reserve=${minimum_available_mb}MB"
		fi
		sleep 10
	done
}

monitor_memory "$min_available_mb" &
monitor_pid=$!

cleanup() {
	kill "$monitor_pid" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

cmake_args=(
	-DCMAKE_BUILD_TYPE=Release
	-DCMAKE_EXPORT_COMPILE_COMMANDS=1
	-DPython3_EXECUTABLE=/usr/bin/python3
	-DPYTHON_EXECUTABLE=/usr/bin/python3
)
if command -v ccache >/dev/null 2>&1; then
  cmake_args+=( -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache )
fi

serial_packages=()
if [[ -n "${COLCON_SERIAL_PACKAGES:-}" ]]; then
  read -r -a serial_packages <<< "$COLCON_SERIAL_PACKAGES"
fi

if [[ "$BUILD_PROFILE" == full ]]; then
  if ((${#serial_packages[@]} == 0)); then
    serial_packages=(ros2_libxr)
  fi
  echo "[build] full profile: serial critical packages"
else
  serial_packages=()
fi
for pkg in "${serial_packages[@]}"; do
	echo "[build] Serial build package: ${pkg}"
	colcon build \
		"${colcon_path_args[@]}" \
		--symlink-install \
		--parallel-workers 1 \
		--packages-up-to "${pkg}" \
		--cmake-args "${cmake_args[@]}" \
		--event-handlers console_direct+ status+
done

# Map changed, staged, and untracked paths under src/ to the colcon packages
# that own them. A changed directory (submodule pointer, untracked nested repo)
# selects every package inside it.
changed_workspace_packages() {
  local -a pkg_lines changed_paths
  mapfile -t pkg_lines < <(colcon list --base-paths src)
  mapfile -t changed_paths < <(
    git -c core.quotePath=false diff --name-only HEAD -- src
    git -c core.quotePath=false ls-files --others --exclude-standard --directory --no-empty-directory -- src
  )
  local line name pkg_path rest changed
  for line in "${pkg_lines[@]}"; do
    IFS=$'\t' read -r name pkg_path rest <<< "$line"
    for changed in "${changed_paths[@]}"; do
      changed="${changed%/}"
      if [[ "$changed" == "$pkg_path" || "$changed" == "$pkg_path"/* || "$pkg_path" == "$changed"/* ]]; then
        echo "$name"
        break
      fi
    done
  done
}

package_args=()
if [[ -n "${COLCON_PACKAGES:-}" ]]; then
  read -r -a requested_packages <<< "$COLCON_PACKAGES"
  package_args+=( --packages-up-to "${requested_packages[@]}" )
elif [[ "$BUILD_PROFILE" != full ]]; then
  mapfile -t changed_packages < <(changed_workspace_packages)
  if ((${#changed_packages[@]})); then
    echo "[build] Changed packages: ${changed_packages[*]}"
    package_args+=( --packages-up-to "${changed_packages[@]}" )
  else
    echo "[build] No changed packages under src/; building the whole workspace"
  fi
fi
echo "[build] Stage 2: build selected packages in parallel"
colcon build \
  "${colcon_path_args[@]}" \
  --symlink-install \
  --parallel-workers "$parallel_workers" \
  --packages-skip "${serial_packages[@]}" \
	"${package_args[@]}" \
	--cmake-args "${cmake_args[@]}" \
	--event-handlers console_direct+ status+
