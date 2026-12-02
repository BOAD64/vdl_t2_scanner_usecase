help:
	@echo \
	"init: once at start"\


init: 
	uv sync
	.venv/bin/pybind11-stubgen mujoco -o typings --ignore-all-errors


debug-t2-cfg:
	uv run python -m mjlab_t2.entities.t2.t2_cfg

debug-base-env:
	uv run python -m mjlab_t2.base_env.base_env