# Informe del TPF (formato ACL, doble columna)

Misma base que el informe del TP Parcial (`acl.sty` en modo `preprint`).

```
make            # compila informe.pdf (latexmk: pdflatex + bibtex las veces que haga falta)
make vigilar    # recompila cada vez que se guarda un archivo
make limpiar    # borra los auxiliares
```
Sin `make`: `latexmk -pdf informe`, o en VS Code con LaTeX Workshop (lee `latexmkrc`).

| Archivo | Contenido |
|---|---|
| `informe.tex` | preámbulo, título, autores; incluye las secciones |
| `secciones/00_resumen.tex` … `05_conclusiones.tex` | resumen, introducción, partes A, B y C, conclusiones |
| `secciones/A_ejecucion.tex` | apéndice: cómo correr cada parte |
| `referencias.bib` | bibliografía (`\citep{clave}` → (Autor, año), `\citet{clave}` → Autor (año)) |
| `figuras/parteA`, `parteB`, `parteC` | imágenes (`\includegraphics{parteC/archivo.png}`) |
| `acl.sty`, `acl_natbib.bst` | estilo ACL ([acl-style-files](https://github.com/acl-org/acl-style-files)) |

Comandos propios:
- `\pendiente{...}`: texto en rojo para lo que falta. Antes de entregar: `grep -rn pendiente secciones informe.tex`.
- `\pregunta{N}{texto}`: pregunta de la consigna en negrita; la respuesta va a continuación.
- `\topico{...}`: nombres de tópicos, nodos, parámetros y archivos en monoespaciado.

Figura a una columna: `figure` con `width=\columnwidth`; a dos columnas: `figure*` con `width=\textwidth`.
