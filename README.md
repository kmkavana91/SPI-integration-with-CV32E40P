\# 128-Bit SPI Controller Integration and UVM-Based Verification with CV32E40P RISC-V



\## Overview



This project presents the \*\*integration and verification of a 128-bit SPI controller with the CV32E40P RISC-V processor\*\* in a simulated SoC environment.



The system integrates:



\*\*CV32E40P RISC-V Core → OBI Interface → Bus Arbitration → DMA → SPI Master/Slave\*\*



The verification environment includes \*\*SystemVerilog Assertions, UVM-based verification, functional coverage, and simulation-based waveform analysis\*\*.



The project was developed and verified using \*\*Vivado 2025.2/XSim\*\* and \*\*Cadence Xcelium/SimVision\*\*.



\---



\## Key Features



\- 128-bit full-duplex SPI communication

\- CV32E40P RISC-V processor integration

\- OBI-based system communication

\- CPU and DMA access through bus arbitration

\- Autonomous DMA-based SPI transfer

\- SPI master and SPI slave implementation

\- DMA interrupt generation and acknowledgement

\- SystemVerilog assertion-based verification

\- UVM-based verification environment

\- Functional coverage analysis

\- Simulation and waveform debugging using XSim and Cadence SimVision



\---



\## System Architecture



The major data path of the system is:



\*\*CV32E40P → OBI → Bus Arbiter → DMA / SPI Subsystem → SPI Master → SPI Slave\*\*



The CV32E40P performs system initialization and control operations. The DMA controller transfers SPI data with reduced CPU involvement, while the bus arbiter coordinates access between the CPU and DMA.



\---



\## Main Modules



\### CV32E40P RISC-V Processor



The CV32E40P acts as the processor in the simulated SoC. It executes the boot program and controls the SPI/DMA subsystem.



\### OBI Interface



The Open Bus Interface (OBI) provides the communication path between the processor, memory, DMA, and peripheral subsystem.



\### Bus Arbiter



The bus arbiter manages shared access between the CPU and DMA during SPI-related operations.



\### DMA Controller



The DMA controller performs autonomous data movement between memory and the SPI subsystem and supports interrupt-based completion handling.



\### SPI Master



The SPI master performs 128-bit serial communication using:



\- SCK

\- CSN

\- MOSI

\- MISO



\### SPI Slave



The SPI slave receives SPI data and provides the corresponding response during full-duplex communication.



\---



\## Verification Methodology



The project uses multiple verification techniques to validate the integrated system.



\### UVM-Based Verification



A UVM-based verification environment is used to exercise the SPI/DMA system and verify expected behavior through testbench-driven scenarios.



\### SystemVerilog Assertions



Assertions are used to check important SPI, DMA, control, and interrupt-related properties during simulation.



\### Functional Coverage



Functional coverage is used to measure the exercised verification scenarios and identify areas that require additional testing.



\### Cadence Xcelium and SimVision



Cadence Xcelium is used for simulation and assertion-oriented verification, while SimVision is used for waveform inspection and debugging.



\### Vivado XSim



Vivado 2025.2 with XSim is used for RTL behavioral simulation and functional verification.



\---



\## Final Verification Results



The final assertion-based verification run reported:



| Verification Metric      | Result |

| ------------------------ | -----: |

| Assertions Checked       | \*\*18\*\* |

| Assertions Passed        | \*\*18\*\* |

| Assertions Failed        |  \*\*0\*\* |

| Assertions Not Exercised |  \*\*0\*\* |



The verification also covers:



\- Boot ROM execution

\- CPU operation

\- DMA configuration and transfer

\- CPU/DMA interaction

\- Bus arbitration

\- 128-bit SPI transfer

\- SPI master/slave communication

\- Receive data verification

\- DMA interrupt generation

\- Interrupt acknowledgement

\- Assertion-based checking

\- UVM-based verification

\- Functional coverage



\---



\## Verification Evidence



\### Overall System Verification



\\<p align="center">

\\<img src="results/overall\_system\_verification.png" width="850">

\\</p>



\### 128-bit SPI Transfer



\\<p align="center">

\\<img src="results/spi\_128bit\_transfer.png" width="850">

\\</p>



\### Complete SPI-DMA Transfer



\\<p align="center">

\\<img src="results/spi\_dma\_transfer\_sequence.png" width="850">

\\</p>



\### CPU and DMA Parallel Operation



\\<p align="center">

\\<img src="results/cpu\_dma\_parallel\_operation.png" width="850">

\\</p>



\### DMA Interrupt Verification



\\<p align="center">

\\<img src="results/dma\_interrupt\_verification.png" width="850">

\\</p>



\### UVM Verification Results



\\<p align="center">

\\<img src="results/uvm\_verification\_results.png" width="850">

\\</p>



\### Assertion-Based Verification



\\<p align="center">

\\<img src="results/assertion\_verification.png" width="850">

\\</p>



\### Functional Coverage



\\<p align="center"> \\<img src="results/functional\_coverage\_report.png" width="850"> \\</p>



Additional verification screenshots are available in the `results/` directory.



\---



\## Tools and Technologies



\- Vivado 2025.2

\- XSim

\- Cadence Xcelium

\- Cadence SimVision

\- SystemVerilog

\- UVM

\- SystemVerilog Assertions

\- RISC-V CV32E40P

\- OBI

\- SPI

\- DMA







\## Repository Structure



```text

SPI-integration-with-CV32E40P/

│

├── boot\_rom.sv

├── bus\_arbiter.sv

├── data\_ram.sv

├── obi\_to\_spi\_bridge.sv

│

├── cv32e40p\_\*.sv

│

├── spi\_master.sv

├── spi\_slave.sv

├── spi\_dma.sv

├── spi\_dma\_assertions.sv

├── spi\_dma\_if.sv

├── spi\_dma\_pkg.sv

│

├── tb\_cv32e40p\_spi.sv

├── tb\_top.sv

│

├── spi\_assertion\_UVM.xpr

├── constraints.xdc

├── spi\_dma\_clock.xdc

│

├── results/

│   ├── Waveform screenshots

│   ├── Assertion results

│   ├── UVM results

│   └── Functional coverage

│

└── README.md

```



\---



\## Future Scope



\- FPGA/hardware implementation and validation

\- Extended SPI configuration support

\- Higher-throughput DMA operation

\- Additional UVM sequences and test scenarios

\- Expanded functional coverage

\- Performance optimization for continuous SPI transfers



\---





\*\*Project:\*\* 128-Bit SPI Controller Integration and UVM-Based Verification with CV32E40P RISC-V Processor



