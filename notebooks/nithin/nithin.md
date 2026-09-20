<hgroup>
 <h1 style="text-align: center;">Nithin Durgam Lab Notebook ECE445</h1>
 <p>Tracking Work done by: Date, Objectives, and Record of What was Done</p>
</hgroup>



## Date: 9/17

### Objectives

- Build Out High Level Flowchart of Chess Project
- Research Open Source Chess Engines

### Results

- Decided to use stockfish and send commands with the UCI interface
- Built out High Level Software Flowchart & Primitive FSM


**Preliminary Game Logic**
![Game Logic](./ece445_software_first_flowchart.png)

**Preliminary Startup Logic** 
![Startup Logic](./ece445_software_first_flowchart.png)

## Date: 9/20

### Objectives

- Create and Decide Repo Structure
- Find/Shop for Initially Agreed Upon components
- Setup CubeMX for STM32 Based on Shopped Components
 


### Results

- Decided Upon Repo Structure
- Finished Componenent Selection
- CubeMX for STM32 Finished with Frequency per Peripheral Sorted out 
- Figured out Rigorous Testing Structure for AS5048A encoders non-linear offset issues
- Switched from all stepper motor architecture to a BLDC for j0 and j1 and stepper for j2 architecture. This is because BLDC will provide higher accuracy.
- Considering a 3:1 belt timing reduction to reduce the output error



**CUBEMX PINOUT**

![CubeMX Pinout](./prelim_stm32_pinout.png)

**Magnetic Encoder Non-Linear Offset Prelimnary Idea**

Output encoder readings to a terminal while rotating each joint and utilize dowel pins at known ground truth positions and read encoder input. 
Take average value and store it into a Look up Table. Make the lookup table sparse since we want quick lookups without eating up too much memory. 
Use Linear interpolation on joint angles to reason about error. 
For example, if a 10 degree encoder reading is 0.3 offset and a 20 degree encoder reading is 0.1 offset and we want to know the angle at a 14 degree encoder reading give the offset 6 wait at 0.3 degrees and 4 wait at 0.1 degree offset.

**Full Arm Error Reasoning**

Assuming that we can get the LUT to be accurate within 0.05 degrees offset as promised in the AS5048A data sheet we can get within 0.08 degrees of accuracy. 
With the motors being +/- 0.25 degrees backlash but with a simple belt reduction it can be reduced to +/- 0.05 degrees (5:1 reduction). 
Mechanically we can be off by ~0.6 mm and electrically ~0.8mm giving the software/vision in particular ~1.5mm of play which would be massive.

