Integration and UVM-Based Verification of a 128-Bit SPI Controller with CV32E40P RISC-V Processor in a Simulated SoC Environment



Overview



This project presents the integration and verification of a 128-bit SPI controller with the CV32E40P RISC-V processor in a simulated SoC environment.



The system integrates the CV32E40P RISC-V processor, OBI interface, bus arbitration, DMA, SPI master/slave, and assertion/UVM-based verification.



The design was developed and verified using Vivado 2025.2 with XSim and Cadence Xcelium/SimVision.



Objectives



Integrate a 128-bit SPI controller with the CV32E40P RISC-V processor.



Enable CPU-controlled and DMA-based SPI data transfers.



Use the OBI interface for communication within the SoC.



Implement bus arbitration for coordinated CPU and DMA access.



Support 128-bit full-duplex SPI communication.



Implement DMA-based autonomous SPI data transfer.



Verify interrupt generation and acknowledgement.



Apply SystemVerilog assertions to verify SPI DMA behavior.



Develop a UVM-based verification environment and testbench.



Evaluate the design using simulation, assertions, waveforms, and coverage.



System Architecture



The system consists of the following major blocks:



CV32E40P RISC-V Processor → OBI Interface → Bus Arbiter → DMA / SPI Subsystem → SPI Master → SPI Slave



The CV32E40P controls the system through memory-mapped operations. DMA is used for autonomous data movement between memory and the SPI subsystem, while the bus arbiter coordinates shared access.



Main Components



CV32E40P RISC-V Processor



The CV32E40P acts as the processor in the simulated SoC. It executes the boot program and controls the SPI and DMA subsystem.



OBI Interface



The Open Bus Interface (OBI) provides the communication path between the processor, memory, DMA, and peripheral subsystem.



Bus Arbiter



The bus arbiter coordinates shared access between the CPU and DMA during SPI-related transfers.



DMA Controller



The DMA controller transfers data between memory and the SPI subsystem with reduced CPU involvement and supports autonomous SPI operation.



SPI Master



The SPI master performs 128-bit serial communication using:



SCK



CSN



MOSI



MISO



SPI Slave



The SPI slave receives the transmitted data and provides the corresponding response during full-duplex communication.



Assertion-Based Verification



SystemVerilog assertions are used to verify important SPI, DMA, control, and interrupt-related behaviors during simulation.



UVM-Based Verification



A UVM-based verification environment and testbench are used to exercise the integrated SPI/DMA system and verify expected behavior.



Verification Environment



The project uses two main simulation and verification flows.



Vivado XSim



Vivado 2025.2 and XSim were used for RTL simulation and functional verification of the integrated CV32E40P, DMA, and SPI system.



Cadence Xcelium



Cadence Xcelium was used for simulation and assertion-based verification of the SPI DMA subsystem.



The verification flow included:



SystemVerilog assertions



SPI DMA behavior checking



Interrupt verification



Testbench-driven verification



Simulation-based protocol checking



Cadence SimVision



Cadence SimVision was used for waveform inspection and debugging of important signals including:



SCK



CSN



MOSI



MISO



DMA control and status



Interrupt signals



CPU/DMA interaction



Assertion-related signals



Verification



The final verification covers:



Boot ROM execution



CV32E40P operation



SPI configuration



DMA configuration and transfer



CPU and DMA interaction



Bus arbitration



128-bit SPI transfer



SPI master/slave communication



Receive data verification



Interrupt generation



Interrupt acknowledgement



Assertion-based verification



UVM-based verification scenarios



Final Assertion Results



The final assertion verification run reported:



18 assertions checked



18 assertions passed



0 assertions failed



0 assertions not exercised



Simulation Results



The design was verified through behavioral simulation using Vivado XSim and through Cadence Xcelium/SimVision-based verification and waveform analysis.



Waveform screenshots and verification results are provided in the repository.



Tools and Technologies



Vivado 2025.2



XSim



Cadence Xcelium



Cadence SimVision



SystemVerilog



UVM-based verification



SystemVerilog Assertions



RISC-V CV32E40P



OBI



SPI



DMA

\## Verification Evidence



\### Overall System Verification



!\[Overall System Verification](results/Overall%20System%20Verification.png)



\### 128-bit SPI Transfer Verification



!\[128-bit SPI Transfer Verification](results/128%20bit%20SPI%20Transfer%20Verification.png)



\### Complete SPI-DMA Transfer Sequence



!\[Complete SPI-DMA Transfer Sequence](results/Complete%20SPI-DMA%20Transfer%20Sequence.png)



\### CPU and DMA Parallel Operation



!\[CPU and DMA Parallel Operation](results/Verification%20of%20CPU%20DMA%20Parallel%20Operation.png)



\### DMA Interrupt Generation and Clear Operation



!\[DMA Interrupt Generation and Clear Operation](results/Verification%20of%20DMA%20Interrupt%20Generation%20and%20Clear%20Operation.png)



\### UVM Verification Results



!\[UVM Verification Results](results/UVM%20Verification%20results.png)



\### Assertion-Based Verification



!\[Assertion-Based Verification](results/Assertion%20Based%20Verification.png)



\### Functional Coverage



!\[Functional Coverage Report](results/Functional%20Coverage%20Report.png)

