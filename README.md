# 🤖 Laboratorios de Robótica: Modelado, Control y Navegación en ROS 2

Bienvenido al repositorio oficial de las prácticas de laboratorio del curso de **Robótica**. Este espacio recopila el desarrollo experimental, los códigos fuente y los informes técnicos orientados al estudio de la cinemática, el control de robots móviles, el mapeo (SLAM) y la navegación autónoma.

---

## 👥 Autores
- **Juan Simón Jaramillo Henao**.
- **Rafael Montoya Pineda**

**Institución:** Universidad Nacional de Colombia - Sede Manizales  
**Facultad:** Ingeniería y Arquitectura  

---

## 🛠️ Herramientas y tecnologías
Los laboratorios están desarrollados utilizando el siguiente ecosistema tecnológico:
- **Lenguajes:** Python 3, \LaTeX (para documentación técnica).
- **Librerías matemáticas:** `numpy`, `scipy` (`scipy.spatial.transform`), `matplotlib`, `roboticstoolbox-python`.
- **Middleware:** ROS 2 (Jazzy / Humble).
- **Simulación y visualización:** Gazebo, RViz2, TF2.
- **Plataforma robótica:** TurtleBot3 (Modelo Burger):
- **Stacks de navegación:** Cartographer (SLAM), Navigation 2 (Nav2):

---

## 📂 Estructura del repositorio y laboratorios

El repositorio está organizado en carpetas independientes para cada laboratorio. A continuación se describe el progreso actual del curso:

### ✅ Laboratorios completados

- **[Laboratorio 1](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_1):** Introducción al entorno de simulación y herramientas básicas de ROS 2. 
- **[Laboratorio 2](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_2): Representación de Pose y Cuaterniones.**
  * Uso de matrices de rotación y cuaterniones (SO(3) y SE(3)).
  * Interpolación esférica (SLERP) y árboles de transformación con TF2.
- **[Laboratorio 3](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_3): Movimiento, Velocidad y Trayectorias.**
  * Integración discreta de odometría e IMU.
  * Generación y evaluación de trayectorias (Quíntica y Trapezoidal).
- **[Laboratorio 4](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_4): Modelado Cinemático y Control en Lazo Cerrado.**
  * Simulación del modelo cinemático tipo bicicleta.
  * Leyes de control: ir a un punto, seguimiento de línea y *Pure Pursuit*.
  * Integración de comandos cinemáticos en Gazebo con el TurtleBot3.
- **[Laboratorio 5](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_5): De lo Reactivo a la Navegación Global (Nav2).**
  * **Navegación Reactiva y Búsqueda:** Vehículo de Braitenberg, Bug2, A* y Transformada de Distancia.
  * **SLAM:** Mapeo de ocupación con Cartographer.
  * **Navegación Autónoma:** Localización con AMCL, mapas de costo, conductas de recuperación (*recoveries*) y evasión de obstáculos con Nav2.
- **[Laboratorio 6](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/blob/Laboratorio_6): Localización, Estimación de Estado y SLAM.**
  * **Odometría (Dead Reckoning):** Simulación del modelo cinemático tipo bicicleta y caracterización del crecimiento acumulativo de incertidumbre mediante matrices de covarianza de ruido.
  * **Filtro de Kalman Extendido (EKF):** Estimación probabilística de pose, propagación temporal de covarianzas y análisis de divergencia en lazo abierto.
  * **Corrección con Landmarks:** Integración de observaciones externas de rango y marcación (*RangeBearingSensor*) y reducción periódica de elipses de incertidumbre mediante innovación.
  * **EKF-SLAM en Python:** Estimación simultánea en línea de la trayectoria del robot y las coordenadas de balizas desconocidas en el espacio de trabajo.
  * **Pipeline Real en ROS 2 (Jazzy Jalisco):** Despliegue de Cartographer y simulación con TurtleBot3 Burger en Gazebo Harmonic, sincronización temporal con `/clock`, monitoreo del grafo de transformaciones (`/tf`, `map` $\rightarrow$ `odom` $\rightarrow$ `base_footprint`) y exportación de submapas de ocupación.
- **[Laboratorio 7](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Laboratorio_7): Cinemática de Manipuladores Robóticos (2R).**
  * **Cinemática Directa y Espacio de Trabajo:** Formulación mediante transformaciones elementales en $SE(2)$ (`ET2`), evaluación de configuraciones articulares y delimitación de fronteras radiales ($r_{\min}$ y $r_{\max}$).
  * **Cinemática Inversa:** Resolución geométrica analítica (*codo arriba* y *codo abajo*), validación de alcanzabilidad y cálculo de error de posicionamiento.
  * **Jacobiano y Singularidades:** Relación entre velocidades articulares y cartesianas, análisis del determinante $\det(J)$ e identificación de configuraciones singulares.
  * **Generación de Trayectorias:** Interpolación articular suave mediante polinomios de quinto orden (`jtraj`) y contraste entre perfiles articulares y trayectorias cartesianas del efector final.
 
- **[Proyecto Final](https://github.com/simonjaramilloh/Curso_Robotica_2026-2/tree/Proyecto_final): Simulación Autónoma de UAV para Inspección de Líneas de 500 kV (STN).**
  * **Escenario de Transmisión de 500 kV (`stn_500kv.sdf`):** Corredor de 5 torres de 50 m separadas cada 450 m con crucetas, cable de guarda y tres conductores de fase con catenaria real.
  * **Modelo del Cuadricóptero y Sensores (`autel_evo_max.urdf`):** Dinámica 3D tipo Autel EVO Max 4T con inclinación de chasis (*pitch/roll*), gimbal motorizado, IMU, magnetómetro, GPS, cámara 4T y doble LiDAR.
  * **Navegación Híbrida y Seguridad Eléctrica (`autel_stn_inspector`):** Despegue/aterrizaje desde tierra, conteo visual de torres, mapeo bilateral con geocerca eléctrica 3D y escudo anticolisión superior.
  * **Resiliencia ante EMI y Evidencia Multimedia:** Perturbaciones de viento lateral, degradación EMI selectiva con fusión EKF adaptativo y grabación de video compuesto en paralelo con nube LiDAR 3D y telemetría.
