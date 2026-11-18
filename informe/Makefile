# Compila el informe:   make        -> informe.pdf
# Borra auxiliares:     make limpiar
# Compila al guardar:   make vigilar
DOC = informe

all: $(DOC).pdf

$(DOC).pdf: $(DOC).tex secciones/*.tex referencias.bib acl.sty
	latexmk -pdf -interaction=nonstopmode -halt-on-error $(DOC)

vigilar:
	latexmk -pdf -pvc -interaction=nonstopmode $(DOC)

limpiar:
	latexmk -c $(DOC)

.PHONY: all vigilar limpiar
