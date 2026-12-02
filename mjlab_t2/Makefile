help:
	@echo \
	"init: once at start"\


init: 
	uv sync
	.venv/bin/pybind11-stubgen mujoco -o typings --ignore-all-errors
