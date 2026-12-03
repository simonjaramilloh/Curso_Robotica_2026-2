# Proyecto Final: Simulación Autónoma de UAV para Inspección de Líneas de 500 kV

Simulación de un UAV cuadricóptero (inspirado en el Autel EVO Max 4T) en ROS 2 Jazzy y Gazebo Harmonic para la inspección de torres y conductores de alta tensión (500 kV, STN).

## Contenido principal
- **Escenario y modelo del UAV:** Corredor de 5 torres de 50 m con catenaria (`stn_500kv.sdf`) y modelo con *pitch/roll*, gimbal, IMU, magnetómetro, GPS, cámara 4T y doble LiDAR (`autel_evo_max.urdf`).
- **Navegación y resiliencia:** Paquete `autel_stn_inspector` con inspección helicoidal bilateral, geocerca eléctrica 3D, escudo anticolisión superior, perturbaciones de viento/EMI con EKF adaptativo y grabación de video compuesto.

## Autores
Juan Simón Jaramillo Henao y Rafael Montoya Pineda — Ingeniería Eléctrica, Universidad Nacional de Colombia, Sede Manizales.
