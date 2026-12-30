# MAE 3260: Yaw Rate-Based PID Torque Vectoring Controller for Improving FSAE EV Performance

**Final group-work report** · December 5, 2026<br>
**Authors:** Neil Morrison (nam248), Arabella Carlos (arc345), Yolanda Zhou (xz886), Brandon Chiang (bcc63), and Ashton Cho (ac2974)

## Introduction

The goal of this project is to control the yaw rate of an FSAE car. Yaw rate is the speed at which the car rotates about its vertical axis. Due to the dynamics of the car, when a driver is steering, the car may experience understeer or oversteer. This is a mismatch between the driver's steering-wheel input and the actual rate at which the car is turning; the rate at which the car turns about its center of mass (COM) is the yaw rate.

Because the FSAE car's four wheels are controlled by independent motors, a controller can automatically correct for understeer and oversteer so the car follows the driver's input. This project develops a PID controller with model-based compensation. FSAE cars have onboard sensors that measure physical quantities used to understand the car's dynamics. The controller determines the corrective torque needed at the wheels; allocating that torque among the four motors is an optimization problem and is outside this project's scope.

## Team contributions

| Student | Contribution |
| --- | --- |
| Yolanda Zhou | Identified vehicle-dynamics physics and laws, and created the control scheme in Simulink. |
| Neil Morrison | Started from the physics acting on the car to derive the transfer function used to control it. |
| Brandon Chiang | Created the state-space form from the system's governing equations. |
| Arabella Carlos | Created block diagrams, helped tune the controller, and analyzed Bode plots. |
| Ashton Cho | Helped tune PID values; generated and analyzed Bode and S-plane plots; calculated poles and zeros and analyzed stability. |

## Vehicle model and important quantities

The model uses a single-track bicycle approximation and small-angle assumptions. The steering angle and vehicle speed establish a desired yaw rate:

$$
r_{ref} = \frac{v_x}{L}\tan(\delta), \qquad e(t)=r_{ref}(t)-r(t)
$$

Here, \(r_{ref}\) is the driver's desired yaw rate, \(r\) is the measured yaw rate, \(v_x\) is longitudinal speed, \(L=a+b\) is wheelbase, and \(\delta\) is steering angle. The remaining variables are:

| Symbol | Meaning |
| --- | --- |
| \(M_{z,TV}\) | Additional yaw moment supplied by torque vectoring |
| \(\beta\) | Vehicle sideslip angle: heading direction relative to the direction of travel |
| \(C_f, C_r\) | Front and rear tire cornering stiffness |
| \(a, b\) | COM-to-front-axle and COM-to-rear-axle distances |
| \(I_z\) | Vehicle yaw moment of inertia |
| \(F_{yf}, F_{yr}\) | Front and rear lateral tire forces |
| \(t_w\) | Track width |
| \(\Delta F_{x,FL}, \Delta F_{x,FR}, \Delta F_{x,RL}, \Delta F_{x,RR}\) | Torque-vectoring changes in longitudinal force at the front-left, front-right, rear-left, and rear-right wheels |

The tire model used in the report is:

$$
F_{yf}=C_f\left(\delta-\beta-\frac{a r}{v}\right), \qquad
F_{yr}=C_r\left(-\beta+\frac{b r}{v}\right)
$$

The yaw moment balance is \(I_z\dot r=aF_{yf}-bF_{yr}+M_{z,TV}\). For an AWD vehicle, the additional yaw moment from differential longitudinal tire forces is:

$$
M_{z,TV}=\frac{t_w}{2}\left(-\Delta F_{x,FL}+\Delta F_{x,FR}-\Delta F_{x,RL}+\Delta F_{x,RR}\right)
$$

![Yaw dynamics free-body diagram showing lateral tire forces, differential longitudinal forces, and the corrective yaw moment](../assets/images/mae3260-yaw-dynamics-free-body.png)

*Yaw dynamics free-body diagram from the report.*

Substituting the tire model into the yaw moment balance gives the vehicle equation:

$$
I_z\dot r=(bC_r-aC_f)\beta-\frac{a^2C_f+b^2C_r}{v}r+aC_f\delta+M_{z,TV}
$$

## Controller and transfer-function derivation

The controller compares the reference yaw rate with the IMU measurement. Its PID correction is:

$$
M_{z,PID}(t)=K_P e(t)+K_I\int_0^t e(\tau)\,d\tau+K_D\dot e(t)
$$

Model-based compensation adds the measured vehicle dynamics back into the control law:

$$
M_{z,comp}(t)=I_z\dot r_{ref}-(bC_r-aC_f)\beta+\frac{a^2C_f+b^2C_r}{v}r-aC_f\delta
$$

The total corrective yaw moment is the sum of the compensation and PID terms:

$$
M_{z,TV}(t)=M_{z,comp}(t)+M_{z,PID}(t)
$$

With this compensation, the closed-loop yaw equation becomes:

$$
I_z\dot r=I_z\dot r_{ref}+K_P(r_{ref}-r)+K_I\int_0^t(r_{ref}-r)\,d\tau+K_D(\dot r_{ref}-\dot r)
$$

Taking the Laplace transform gives an ideal unity response when the model and sensors match perfectly. The report then drops the \(I_z\dot r_{ref}\) feedforward term to avoid amplifying sensor noise. The resulting closed-loop transfer function is:

$$
\frac{R(s)}{R_{ref}(s)}=\frac{K_Ds^2+K_Ps+K_I}{(I_z+K_D)s^2+K_Ps+K_I}
$$

The first block diagram in the report is the ordinary feedback loop: reference yaw rate → error calculation → PID controller → vehicle → measured yaw rate fed back to the error calculation. The second adds model-based compensation to the controller torque, accounting for vehicle geometry and tire properties before applying the command to the vehicle.

![Yaw-rate PID feedback block diagram without model-based compensation](../assets/images/mae3260-feedback-block-diagram.png)

*Figure 1. Block diagram without model-based compensation.*

![Yaw-rate PID feedback block diagram with model-based compensation](../assets/images/mae3260-model-based-compensation-block-diagram.png)

*Figure 2. Block diagram with model-based compensation.*

The report also shows the Simulink implementation of the PID controller and torque-vectoring allocation, including saturation limits:

![Simulink yaw-rate PID and torque-vectoring controller](../assets/images/mae3260-simulink-pid-torque-vectoring.png)

![Simulink controller with integral and vehicle-moment saturation blocks](../assets/images/mae3260-saturated-pid-simulink.png)

## State-space model

The report compares the car without torque vectoring to the car with torque vectoring. For constant longitudinal velocity \(v\), the lateral-force and yaw-moment balances give a two-state model with \(x=[\beta\; r]^T\), steering input \(u=\delta\), and yaw-rate output \(y=r\):

$$
\dot{x}=A_0x+B_0\delta, \qquad y=\begin{bmatrix}0&1\end{bmatrix}x
$$

$$
A_0=\begin{bmatrix}
-\dfrac{C_f+C_r}{mv} & \dfrac{bC_r-aC_f}{mv^2}-1 \\
\dfrac{bC_r-aC_f}{I_z} & -\dfrac{a^2C_f+b^2C_r}{I_zv}
\end{bmatrix}, \qquad
B_0=\begin{bmatrix}\dfrac{C_f}{mv}\\[3pt]\dfrac{aC_f}{I_z}\end{bmatrix}
$$

Torque vectoring adds the yaw-moment input \(M_{z,TV}\), with input direction \(B_{Mz}=[0\; 1/I_z]^T\). For the controller, the report adds an integral-error state \(z(t)=\int_0^t(r_{ref}-r)\,d\tau\). This provides a state-space representation for comparing the uncontrolled vehicle dynamics with the torque-vectoring controller.

With torque vectoring, the augmented state is \(x=[\beta\;r\;z]^T\), the inputs are steering angle and its rate \(u=[\delta\;\dot\delta]^T\), and the output is yaw rate. Under the report's constant-speed and small-angle assumptions:

$$
A_{TV}=\begin{bmatrix}
-\dfrac{C_f+C_r}{mv} & \dfrac{bC_r-aC_f}{mv^2}-1 & 0 \\
0 & -\dfrac{K_P}{I_z+K_D} & \dfrac{K_I}{I_z+K_D} \\
0 & -1 & 0
\end{bmatrix}
$$

$$
B_{aug}=\begin{bmatrix}
\dfrac{C_f}{mv} & 0 \\
\dfrac{K_Pv}{(I_z+K_D)(a+b)} & \dfrac{v}{a+b} \\
\dfrac{v}{a+b} & 0
\end{bmatrix}, \qquad C_{TV}=\begin{bmatrix}0&1&0\end{bmatrix}, \qquad D_{TV}=\begin{bmatrix}0&0\end{bmatrix}
$$

The report's Simulink tire-model diagram shows how steering angle, yaw rate, speed, and the front/rear cornering stiffnesses produce the lateral tire forces used in this state-space model:

![Simulink diagram for the linear front and rear tire model](../assets/images/mae3260-linear-tire-model-simulink.png)

## PID tuning and response

The tuning goals were a rise time below 50 ms, overshoot below 2%, and settling time below 0.3 s. The simulation includes saturation on both the integral term and total vehicle moment to represent actuator and vehicle limits.

| Parameter | Value |
| --- | ---: |
| Front cornering stiffness, \(C_f\) | 1500 N/rad |
| Rear cornering stiffness, \(C_r\) | 1700 N/rad |
| COM to front axle, \(a\) | 0.8 m |
| COM to rear axle, \(b\) | 0.5 m |
| Vehicle mass, \(m\) | 200 kg |
| Yaw inertia, \(I_z\) | 32 kg·m² |
| Proportional gain, \(K_P\) | 4836 |
| Integral gain, \(K_I\) | 18,467 |
| Derivative gain, \(K_D\) | 5.5 |
| Integral-output saturation | ±2000 N·m |
| Control-moment saturation | ±3000 N·m |

With a step input, the tuned controller achieved a 10–90% rise time of 0.025 s, no overshoot, and a 98% settling time of 0.25 s. The report notes that the ideal step assumes an instantaneous steering input, while a real driver rotates the wheel gradually. Moment saturation also limits the initial response because a real vehicle has inertia and finite wheel-actuator torque.

![Yaw-rate response plot comparing the real yaw rate with the reference](../assets/images/mae3260-yaw-rate-response-plot.png)

*Yaw rate tracks the reference after the step input, with a small transient dip before settling.*

![Required corrective yaw moment and total yaw moment response](../assets/images/mae3260-yaw-moment-response-plot.png)

*The required correction is constrained by the simulated vehicle-moment saturation.*

## Stability and frequency response

For the closed-loop transfer function, the poles are roots of the denominator and the zeros are roots of the numerator. The report's stability conditions are:

$$
I_z+K_D>0, \qquad K_P>0, \qquad K_I>0
$$

Using the tuned gains and \(I_z=32\,\mathrm{kg\,m^2}\), the calculated pole and zero locations are:

| | Locations (s⁻¹) |
| --- | --- |
| Poles | −3.94, −125.02 |
| Zeros | −3.84, −875.44 |

Both poles are real and negative, so the modeled system is stable and has no oscillatory pole mode. Both zeros are also in the left half-plane. One pole and one zero are close together, so their effects partially cancel and the response behaves nearly like a first-order system.

The Bode magnitude starts near 0 dB and decreases to about −16 dB as frequency increases. This means the system follows the reference closely at low frequencies and is less responsive to rapid, high-frequency changes. The phase reaches a minimum lag of −48.6° at approximately 336 rad/s. The report's S-plane plot places all poles and zeros in the left half-plane, consistent with the stability calculation.

![Bode magnitude and phase plots for the yaw-rate closed-loop transfer function](../assets/images/mae3260-bode-plot.png)

![S-plane pole-zero map for the tuned yaw-rate controller](../assets/images/mae3260-s-plane-pole-zero-map.png)

*The pole-zero map shows the real poles and zeros in the left half-plane.*

## Original report

The equations, block diagrams, Bode plots, and S-plane plots above are presented as a readable web report. The original submitted document is available as a supplement: [open or download the original PDF](../assets/pdfs/MAE3260_FinalGroupWork_proposal.pdf).

## Reference

1. Milliken, William F., and Douglas L. Milliken. *Race Car Vehicle Dynamics*. Society of Automotive Engineers, 1995.
