# Source in every Ubuntu terminal after `conda activate planenv`.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  printf '%s\n' 'Use: source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash' >&2
  exit 2
fi
if [[ -z "${CONDA_PREFIX:-}" || ! -x "$CONDA_PREFIX/bin/python" ]]; then
  printf '%s\n' 'Activate planenv before sourcing this file.' >&2
  return 2
fi
export planenv_python="$CONDA_PREFIX/bin/python"
"$planenv_python" -c 'import sys; from pathlib import Path; assert Path(sys.prefix).name == "planenv", sys.prefix' || return
_visual_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)" || return
source /opt/ros/noetic/setup.bash || return
if [[ -f "$_visual_workspace/devel/setup.bash" ]]; then
  source "$_visual_workspace/devel/setup.bash" || return
fi
planenv_site="$("$planenv_python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')" || return
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
if [[ -r /usr/lib/x86_64-linux-gnu/libffi.so.7 ]]; then
  export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libffi.so.7${LD_PRELOAD:+:$LD_PRELOAD}"
fi
unset _visual_workspace
"$planenv_python" - <<'PY'
import sys
from pathlib import Path
import numpy, scipy, osqp
root=Path(sys.prefix).resolve()
for module,version in ((numpy,'1.24.4'),(scipy,'1.10.1'),(osqp,'1.0.4')):
    assert root in Path(module.__file__).resolve().parents, (module.__name__,module.__file__)
    assert module.__version__==version, (module.__name__,module.__version__,version)
print('PLANENV_READY:',sys.executable)
PY
