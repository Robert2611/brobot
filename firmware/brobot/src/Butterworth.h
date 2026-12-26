#ifndef BUTTERWORTH_H
#define BUTTERWORTH_H
#include "math.h"


//not used yet, but intersting:
//http://www.exstrom.com/journal/sigproc/
class Butterworth
{
public:
	float filter(float input);
	void calculateCoefficients(float frequency_ratio);

private:
	float a0 = 0, a1 = 0, a2 = 0;
	float b0 = 0, b1 = 0, b2 = 0;
	float w0 = 0, w1 = 0, w2 = 0;
	float lastResult = 0;
};
#endif