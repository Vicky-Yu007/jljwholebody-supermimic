#include "jljwholebody_deploy/stick_feedback.hpp"
static thread_local jljwholebody_deploy::StickFeedback predictor;
extern "C" void reset_feedback(){predictor.reset();}
extern "C" void correct_feedback(double *q,double *v,unsigned age,double kd){predictor.correct(q,v,age,kd);}
extern "C" void record_feedback(const double *u){predictor.record(u);}
