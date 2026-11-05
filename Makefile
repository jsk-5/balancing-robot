UV ?= uv
VENV ?= .venv
PYTHON ?= python3

.DEFAULT_GOAL := setup
.PHONY: setup venv check-uv

# Create the environment and install the dependencies declared in pyproject.toml.
setup: check-uv
	UV_PROJECT_ENVIRONMENT="$(VENV)" $(UV) sync --python "$(PYTHON)"

venv: $(VENV)/bin/python

$(VENV)/bin/python: | check-uv
	$(UV) venv --python "$(PYTHON)" "$(VENV)"

check-uv:
	@command -v "$(UV)" >/dev/null 2>&1 || { echo "uv is required. Install uv, then run make setup again." >&2; exit 1; }
