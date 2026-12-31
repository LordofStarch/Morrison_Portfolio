# Mechanical Engineering Portfolio

A responsive portfolio built with plain HTML, CSS, and JavaScript. No build step or external dependencies are required; Google Fonts are optional.

## Pages

- `index.html` — About Neil, capabilities, and contact information.
- `academic.html` — Academic coursework and projects.
- `engineering.html` — Engineering projects.
- `mini-arm-controller.html` — Mini Arm controller design, controls, testing, and related rover-arm sensing work.
- `automated-phenotyping-platform.html` — Automated plant phenotyping platform design, sensing, and precision testing.

Shared styles are in `styles.css`, and the responsive navigation behavior is in `script.js`. Each academic card opens a standalone HTML project page. Source Markdown is kept in `academic-projects/`, with its referenced media in `assets/`. Mini Arm and phenotyping project media and source PDFs are stored in their respective `assets/` subdirectories.

## Personalize

1. Update the name, project content, and contact link in the relevant HTML page.
2. Add project photos or renders and replace the schematic illustrations as desired.
3. Update page titles and descriptions in each page's `<head>` section.

## Publish with GitHub Pages

The site is hosted directly from this repository. In repository **Settings → Pages**, choose **Deploy from a branch**, then select `main` and `/ (root)`. The About page is the homepage; the other pages are available at `/academic.html` and `/engineering.html`.
