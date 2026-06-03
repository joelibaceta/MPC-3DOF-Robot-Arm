# Robot Antropomórfico de 3 GDL — Trabajo Parcial

Modelado y simulación en MATLAB/Octave de un robot antropomórfico de 3 grados de
libertad (3R): **cinemática directa, inversa, diferencial, singularidades, control
cinemático y dinámica**.

Modelo real de referencia: Zhou, Zhang & Li (2022),
*"Model Predictive Control Design of a 3-DOF Robot Arm Based on Recognition of Spatial
Coordinates"*, [arXiv:2209.01706](https://arxiv.org/abs/2209.01706).

## Estructura del repositorio

```
matlab/                  Funciones de la asignación + scripts (MATLAB/Octave)
  robotParams.m          Parámetros geométricos e inerciales del robot
  fkine.m                Cinemática directa
  ikine.m                Cinemática inversa cerrada (hasta 4 soluciones)
  jacob3.m               Jacobiano geométrico + det + manipulabilidad
  trajCubic.m            Interpolador cúbico (control cinemático articular)
  trajQuintic.m          Interpolador quíntico
  armDynamics.m          M(q), C(q,qd), g(q) por Jacobianos + Christoffel
  fwdDyn.m               Dinámica directa (qdd dado tau)
  s1_forward_kinematics.m        Sección 1: FK + espacio de trabajo
  s2_inverse_kinematics.m        Sección 2: IK (4 soluciones)
  s3_jacobian_singularities.m    Sección 3: Jacobiano y singularidades
  s4_kinematic_control.m         Sección 4: interpoladores + resolved-rate (DLS)
  s5_dynamics.m                  Sección 5: par gravitatorio + control par-calculado
  runAll.m               Ejecuta S1..S5 y genera todas las figuras
  utils/                 Helpers básicos (separados de la asignación)
    DH.m                 Transformación homogénea de un eslabón (DH estándar)
    plotArm.m            Dibujo del robot
    equalCube.m          Aspecto 3D cúbico
    breakWrap.m          Corte de curvas angulares envueltas
    wrapToPi.m           Envoltura de ángulos a (-pi, pi]
    saveFig.m            Guardado de figuras (MATLAB/Octave)

informe/
  informe.tex            Informe LaTeX (8 secciones según rúbrica)
  figs/                  Figuras generadas por los scripts MATLAB
  informe.pdf            Informe compilado (19 páginas)

docs/
  paper-knowledge.md     Conocimiento extraído del paper de referencia
```

## Cómo ejecutar

### 1) Simulación (genera las figuras)

Con **GNU Octave**:
```bash
cd matlab
octave --no-gui runAll.m
```

Con **MATLAB**: abrir `matlab/` y ejecutar `runAll`.

Esto genera las 10 figuras en `informe/figs/` y valida numéricamente cada bloque
(errores del orden de 1e-16).

### 2) Compilar el informe

```bash
cd informe
pdflatex informe.tex
pdflatex informe.tex     # segunda pasada (índice y referencias)
```

> El informe usa inclusión robusta de figuras: compila aunque las figuras aún no se
> hayan generado (muestra un recuadro "Figura pendiente"). Ejecutar primero `runAll.m`
> para incluir las figuras reales.

## Validación numérica

| Bloque | Verificación | Resultado |
|--------|--------------|-----------|
| FK     | numérica vs analítica (ec. 7 del paper) | error 0.0 |
| Jacobiano | det(Jp) vs −a₂a₃s₃(a₂c₂+a₃c₂₃) | error 3e-18 |
| IK     | roundtrip (IK→FK), 4 soluciones | error ~1e-16 |
| Singularidades | codo (q₃=0) y hombro (R=0) | det≈0 |
| Control resolved-rate | seguimiento de recta hacia el borde | error final < 1 mm (DLS estable) |
| Dinámica | M simétrica def. positiva; control par-calculado | error postura 0° |

## Supuestos de diseño

El paper no entrega numéricamente las longitudes de eslabón; se asumen
`a2 = 0.25 m`, `a3 = 0.20 m` (brazo de escritorio con servos DS3218), declarados en
`robotParams.m` y en el informe.
