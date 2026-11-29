# Melchior Flight Computer

## TODO
- [x] Map sensor axes according to PCB indicators
- [x] Add LPF2 functions for ASM330 gyro and accel
- [ ] Revise SiL tests
- [ ] Evaluate main loop time-determinism
- [ ] Set up logging

### Nice To Haves
Features listed below are on the back burner for now.
- [ ] ASM330 FIFO Mode Implementation
    Will enable better pre-launch history without MCU overhead
- [ ] Launch interrupt configuration
- [ ] ASM330 offset calibration using X, Y, and Z_OFS_USR (73h, 74h, 75h)