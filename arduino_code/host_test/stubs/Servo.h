#pragma once
struct Servo { int angle = -1; void attach(int) {} void write(int a) { angle = a; } };
