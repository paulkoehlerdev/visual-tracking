.PHONY: setup

setup:
	uv sync --locked
	uv run --no-sync python scripts/download_data.py
