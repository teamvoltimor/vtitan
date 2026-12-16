---
title: Plan the major dependency upgrades
priority: p2
section: vtitan
topics:
    - deps
    - major-upgrades
---
Revisión de majors el 2026-12-16 (informe `/tmp/opencode/sweep/major-review-2026-12-16.tsv`; copia durable `~/Dev/sweep-2026-12-16/major-review-2026-12-16.tsv`). Formato: **actual → última del mismo major → última major**.

Hallazgos en este repo: **13 pares repo/paquete**, **13 paquetes únicos**.

**TypeScript/JS**
- `@mui/icons-material`: 7.3.11 → 7.3.11 → **9.6.0**
- `@mui/lab`: 7.0.1-beta.25 → 7.0.0 → **9.0.0-beta.11**
- `@mui/material`: 7.3.11 → 7.3.11 → **9.6.0**
- `@types/node`: 24.19.2 → 24.19.5 → **26.6.12**
- `@vitejs/plugin-react`: 5.2.0 → 5.2.0 → **6.3.1**
- `express`: 4.16.4 → 4.22.3 → **5.3.0**
- `jsdom`: 26.1.0 → 26.1.0 → **31.3.0**
- `open`: 6.0.0 → 6.4.0 → **11.0.4**
- `typescript`: 5.9.3 → 5.9.3 → **7.0.2**
- `vite`: 7.3.7 → 7.3.8 → **8.4.4**
- `vitest`: 4.1.12 → 4.1.12 → **5.1.2**

**Python**
- `numpy-typing-compat`: 20250818.1.25 → 20250818.2.3 → **20261209.2.6**
- `ty`: 0.0.37 → 0.0.115 → **1.4.0**

**Notas de migración y orden sugerido**
- Alinear con NumPy 2/typing-compat.
- ty 1.x: evaluar como checker separado; no sustituir mypy sin prueba.
- MUI 9: actualizar junto con @mui/material.
- MUI 9: revisar componentes lab y versiones beta.
- MUI 9: migración grande de theming/Grid/estilos; PR propio separado de tooling.
- Alinear @types/node con Node real; no saltar a 26 si el runtime es 22/24.
- Plugin React 6 alineado con Vite 8.
- Express 5: breaking en routing/middleware; probar la API y error handlers.
- jsdom 31 va con Vitest 5; revisar requisitos de Node y APIs DOM en tests.
- open 11: revisar API/ESM.
- TypeScript 7: revisar tsconfig/opciones eliminadas y plugins (typescript-eslint) antes de subir; probar `tsc --noEmit` aislado.
- Vite 8 + @vitejs/plugin-react 6 + Vitest 5 juntos.
- Vitest 5 + jsdom 31 + @testing-library/jest-dom 8 en un solo PR; revisar config/setup de tests.
- Separar MUI 7→9 y Express 4→5 en PRs propios; alinear `@types/node` con el Node real (hoy 22 en los Dockerfiles) en vez de saltar a 26 a ciegas; subir Vite 8 + plugin-react 6 + Vitest 5 + jsdom 31 + jest-dom 8 juntos. Revisar `ty` 1.x como checker aparte, sin sustituir mypy sin prueba.

Gate: aplicar majors en PRs pequeños por bloque (tooling/tests, runtime, CLI/API), sin mezclar cambios de runtime con tooling; `build`/`typecheck`/`test`/`lint` verdes en cada paso. No tocar tareas/snapshots generados.
