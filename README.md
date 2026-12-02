# Laboratorio 4: Modelado Cinemático y Control en Lazo Cerrado

Práctica sobre cinemática de vehículos no holonómicos (modelo bicicleta y diferencial), leyes de control en Python y despliegue en Gazebo con ROS 2 (TurtleBot3 Burger).

## Contenido principal
- **Modelado en Python:** Modelo cinemático tipo bicicleta, análisis del Centro Instantáneo de Rotación (ICR) y controladores *ir a un punto*, *seguimiento de línea* y *Pure Pursuit*.
- **Control en ROS 2 y Gazebo:** Teleoperación (`turtlebot3_teleop`) y nodo de control proporcional `go_to_goal` suscrito a `/odom` y publicando en `/cmd_vel`.

## Autores
Juan Simón Jaramillo Henao y Rafael Montoya Pineda — Universidad Nacional de Colombia, Sede Manizales.
