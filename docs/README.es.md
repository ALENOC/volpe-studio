<p align="center">
  <img src="../assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.it.md">Italiano</a> |
  <a href="README.de.md">Deutsch</a> |
  <a href="README.fr.md">Français</a> |
  <b>Español</b> |
  <a href="README.pt.md">Português</a> |
  <a href="README.zh.md">简体中文</a>
</p>

<p align="center">
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/github/v/release/ALENOC/volpe-studio?include_prereleases&label=release&color=f0954a" alt="Release"></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue" alt="License: GPL-3.0-or-later"></a>
  <a href="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml"><img src="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml/badge.svg?branch=main" alt="Package"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/status-beta-orange" alt="Status: beta"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/Linux-amd64-333?logo=linux&logoColor=white" alt="Linux amd64"></a>
  <a href="../volpe/README.md"><img src="https://img.shields.io/badge/Rust-stable-b7410e?logo=rust&logoColor=white" alt="Written in Rust"></a>
  <a href="MANUAL.md"><img src="https://img.shields.io/badge/MCP%20server-18%20tools-6f42c1" alt="MCP server: 18 tools"></a>
</p>

Software libre para Linux para el escáner 3D 3DMakerpro **Fox**: escanear, limpiar, medir y exportar. Escrito en Rust.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio con el modelo terminado de una figura de oso" width="100%">
</picture>
<br>
<sub>Una figura de oso escaneada con el Fox y abierta en Volpe Studio. Los escaneos en bruto fueron limpiados, alineados y unidos <b>por un asistente de IA mediante el servidor MCP</b> de Volpe Studio. También usó scripts propios: ver más abajo.</sub>
</p>

> **Esto es una beta.** Se ha probado con un solo Fox, en un solo ordenador con Ubuntu. Guarda una copia de lo importante.
>
> **Necesitas el archivo de calibración de tu propio escáner** (`calib_<número de serie>.txt`). Volpe Studio no puede crearlo ni descargarlo, y no puede escanear sin él. Si no lo tienes, pídelo a quien vendió o fabricó tu escáner. Abrir, editar y medir modelos funciona sin escáner.

## Qué hace

- **Escanear** a mano o sobre plato giratorio, con vista previa 3D en directo
- **Limpiar**: fondo, puntos aislados, piezas sueltas, agujeros, suavizado
- **Reparar** un escaneo en el que el objeto quedó registrado dos veces
- **Unir** varios escaneos del mismo objeto en un solo modelo
- **Medir** distancias, ángulos, áreas, volúmenes, secciones y grosores
- **Texturizar** con fotos normales (el Fox solo ve tonos de gris)
- **Exportar** a PLY, OBJ, STL, XYZ, ASC y OFF, para impresión 3D o CAD
- **Trabajar con asistentes de IA** mediante el servidor MCP incluido
- Siete idiomas, tema oscuro y claro

## Del escaneo en bruto al modelo terminado, con IA

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="Escaneo en bruto" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="Después del asistente de IA" width="49%">
</picture>
<br>
<sub><b>La optimización la hizo un asistente de IA con MCP, no un solo clic en el programa.</b> Izquierda: un escaneo en bruto en el que se perdió el seguimiento y el oso quedó registrado dos veces. Derecha: el resultado. El asistente usó las herramientas MCP para la primera alineación y la superficie final, y scripts propios para recolocar 940 fotogramas de tres escaneos, quitar el fondo y corregir las puntas de la nariz y los pies. La parte de abajo procede de dos escaneos anteriores. Estos pasos son ahora herramientas MCP y botones del programa.</sub>
</p>

## Instalación

Descarga el `.deb` para Ubuntu 22.04 o posterior, o Debian 12 o posterior (amd64) desde las [versiones publicadas](https://github.com/ALENOC/volpe-studio/releases) y después:

```bash
sudo apt install ./volpe_*_amd64.deb
```

## Primer escaneo

1. Conecta el escáner e importa su archivo de calibración desde el menú **Dispositivo**.
2. Elige **A mano**. Mantén el objeto a 25-40 cm y baja el brillo hasta que no aparezca rojo.
3. Si el escáner está quieto y giras el objeto, marca **Ignorar el fondo** y deja al menos 5 cm libres detrás del objeto.
4. Pulsa **Escanear** y muévete despacio. Si se pierde el seguimiento, vuelve a una parte ya escaneada y espera.
5. Pulsa **Terminar** y espera: es cuando se corrigen las pequeñas desviaciones.
6. En **Editar**, usa **Procesar** para convertir los puntos en una superficie.

Si el objeto aparece doble, abre **Dispositivo** > **Fotogramas del escaneo** y pulsa **Reparar escaneo**: cada fotograma vuelve a su sitio.

Para completar la parte de abajo, escanea el objeto otra vez en otra posición. En **Editar** muestra los dos escaneos y pulsa el botón grande **Alinear**. Después elige **Unir desde los fotogramas (mejor calidad)**, o **Rellenar solo lo que falta a la referencia** para añadir solo las zonas que faltan.

## Asistentes de IA: el servidor MCP

MCP es una forma habitual con la que los asistentes de IA usan programas. Volpe Studio incluye un servidor, `volpe-mcp`, que ofrece 18 herramientas al asistente. Pides las cosas con tus palabras, por ejemplo:

- "En este escaneo el objeto está doble. Repáralo y enséñame el resultado."
- "Limpia este escaneo, cierra los agujeros y guarda un STL para imprimir."
- "Alinea estos dos escaneos, únelos y dime cuánto mide el modelo."
- "¿Qué grosor tienen las paredes de esta pieza? Mide una sección a 20 mm."

### Qué puede hacer

| Herramientas | Para qué sirven |
|---|---|
| `check_scan` | decir cómo de bueno es un escaneo y qué hacer después |
| `repair_scan` | volver a colocar cada fotograma: corregir un objeto doble o unir varios escaneos con el mejor detalle |
| `complete_scan` | rellenar solo las zonas que faltan con otro escaneo |
| `clean_scan` | quitar el fondo y las piezas sueltas |
| `view_model` | ver el modelo: imágenes desde un máximo de ocho lados |
| `process_mesh` | reparar, suavizar, simplificar y reconstruir una superficie, con detalle ajustable |
| `align_meshes` | alinear dos escaneos y unirlos |
| `measure_mesh` | área, volumen, secciones, grosor de paredes, curvatura |
| `mesh_info` | tamaño, puntos y triángulos de un modelo |
| `convert` | cambiar de formato: PLY, OBJ, STL, ASC, XYZ |
| `fuse` | unir mapas de profundidad en puntos o en una superficie |
| `probe` `capture` | encontrar el escáner y tomar pares de imágenes |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | leer y guardar archivos de calibración, listar los niveles de brillo |
| `turntable_discover` | listar los puertos serie de los platos giratorios |

Un trabajo habitual: revisar el escaneo, repararlo, rellenar lo que falta, crear la superficie y mirar el resultado.

### Qué no puede hacer

No controla la ventana del programa y no realiza escaneos a mano. Trabaja con archivos: abre el resultado en Volpe Studio para verlo. No puede inventar lo que el escáner no vio: los agujeros cerrados son una suposición.

### Conectar un asistente

Abre **Archivo** > **Ajustes** > **Asistentes de IA**, pulsa **Copiar** y pega el texto en los ajustes MCP de tu asistente. **Comprobar el servidor** indica si funciona.

```json
{
  "mcpServers": {
    "volpe": { "command": "/usr/bin/volpe-mcp" }
  }
}
```

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/mcp-settings-light.png">
  <img src="images/mcp-settings-dark.png" alt="La página Asistentes de IA de los ajustes" width="100%">
</picture>
</p>

### Tú decides qué se permite

- **Permitir asistentes de IA** activa o bloquea todas las herramientas.
- **Permitir el uso del escáner** se refiere al escáner y a los puertos de los platos giratorios.
- **Permitir imágenes de los modelos** está desactivado al principio. Cuando se activa, el asistente puede ver lo que has escaneado.
- **Limitar a una carpeta** mantiene las herramientas dentro de una sola carpeta.

El servidor funciona en tu ordenador, solo cuando el asistente lo inicia, y no abre puertos de red. Las respuestas de las herramientas (nombres de archivos, medidas, número de serie del escáner, valores de un archivo de calibración) sí llegan al asistente y, posiblemente, a la empresa que lo gestiona. Las herramientas nunca reemplazan un archivo que ya existía. Revisa el resultado de todos modos.

## Límites que conviene conocer

- Los objetos brillantes, transparentes o muy oscuros dejan agujeros: ayuda un espray matificante.
- Los objetos lisos y redondos (una bola, un cilindro) no ofrecen referencias al seguimiento.
- Los movimientos rápidos pueden perder el seguimiento y registrar el objeto dos veces. **Reparar escaneo** suele corregirlo, pero no siempre.
- Aún sin verificar: otros Fox, platos giratorios motorizados, el anillo de luz y proyectos creados con un teléfono.
- Las traducciones necesitan la revisión de hablantes nativos.

## Problemas e ideas

Abre una [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) y elige el formulario adecuado. No publiques tu archivo de calibración ni tu número de serie, y recuerda que un archivo `.frames` contiene la forma de lo que escaneaste.

## Más

- [Manual: todas las funciones, línea de comandos, compilación (en inglés)](MANUAL.md)
- [Contribuir (en inglés)](../CONTRIBUTING.md)

## Licencia

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio es software libre bajo la [GNU GPL](../LICENSE), versión 3 o posterior, sin ninguna garantía. Lo que escaneas es tuyo. [La licencia explicada con palabras sencillas](license/es.md).

Proyecto independiente, no afiliado a 3DMakerpro ni aprobado por ella. Los nombres de productos pertenecen a sus propietarios y solo indican el hardware compatible.
