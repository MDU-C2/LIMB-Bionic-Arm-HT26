# Shoulder

Three stepper axes share the shoulder SPI bus. The normal controller reads
absolute encoders and forwards elbow counts over SPI. Verify the installed
PCB pinout, gear ratios and axis limits against the source before applying power.

The [standalone test](test/README.md) checks one motor without CAN.

See [robot firmware](../README.md) for project selection.
