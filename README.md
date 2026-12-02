# Laboratorio 3: Movimiento, Velocidad y Trayectorias en ROS 2

Práctica orientada a la integración temporal de velocidad angular, simulación de IMU en ROS 2, generación de perfiles de trayectoria y visualización con TF2 y RViz2.

## Contenido principal
- **Integración de orientación:** Integración discreta en Euler y cuaterniones, y nodos `imu_integrator` e `imu_simulator` publicando en `/imu` y `/tf` (`world` $\rightarrow$ `imu_link`).
- **Trayectorias y SLERP:** Comparación entre trayectorias quíntica y trapezoidal, e interpolación esférica con `Slerp`.
- **Visualización:** Monitoreo del movimiento angular en RViz2.

## Autores
Juan Simón Jaramillo Henao y Rafael Montoya Pineda — Universidad Nacional de Colombia, Sede Manizales.
