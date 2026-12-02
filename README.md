# Laboratorio 2: Representación de Pose, Cuaterniones y Transformaciones en ROS 2

Práctica enfocada en rotaciones tridimensionales en $SO(3)$, álgebra de cuaterniones, cálculo de error angular, interpolación esférica (SLERP) y árboles de transformación con TF2 y RViz2.

## Contenido principal
- **Representaciones de orientación:** Conversión entre matrices de rotación y cuaterniones (`[x, y, z, w]`) y comprobación de no conmutatividad ($R_1 R_2 \neq R_2 R_1$).
- **Publicación y TF2:** Nodos en ROS 2 (`pose_publisher` y `tf_broadcaster`) y visualización de marcos (`world` y `robot`) en RViz2.
- **Error y SLERP:** Cálculo de error angular relativo e interpolación esférica uniforme en 5 pasos.

## Autores
Juan Simón Jaramillo Henao y Rafael Montoya Pineda — Universidad Nacional de Colombia, Sede Manizales.
