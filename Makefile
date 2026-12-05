.PHONY: install run debug clean lint lint-strict

VENV = .venv

install:
	uv sync

run:
	PYGAME_HIDE_SUPPORT_PROMPT=1 uv run python fly_in.py $(ARGS)

debug:
	PYGAME_HIDE_SUPPORT_PROMPT=1 uv run python -m pdb fly_in.py $(ARGS)

lint:
	uv run flake8 . --extend-exclude=.venv
	uv run mypy . --warn-return-any --warn-unused-ignores \
	--ignore-missing-imports --disallow-untyped-defs \
	--check-untyped-defs

clean:
	rm -rf __pycache__ src/__pycache__ .mypy_cache

fclean: clean
	rm -rf $(VENV)

re: install fclean