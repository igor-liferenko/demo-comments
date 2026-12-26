all:
	@echo NoOp

eps:
	@make --no-print-directory `grep -o '^\S*\.eps' Makefile`

.PHONY: $(wildcard *.eps)

001.eps: 001.gif
	@convert $< $@
002.eps: 002.gif
	@convert $< $@
