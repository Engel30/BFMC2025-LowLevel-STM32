/*
 * PID.c
 *
 *  Created on: Dec 17, 2022
 *      Author: Federico Brunella
 */
#include<PID.h>
//bool DEBUG = false;

void init_PID(PID* p, float Tc, float u_max, float u_min){
	//Set PID parameters
	p->Tc = Tc;
	p->u_max = u_max;
	p->u_min = u_min;
}

//This function sets PID tuning parameters (standard form)
void tune_PID(PID* p, float Kp, float Ki, float Kd, float Kb){
	//Set tuning parameters (standard form)
	p->Kp = Kp; //gain
	p->Ki = Ki; //integral time
	p->Kd = Kd; //derivative time
	p->Kb = Kb; //parameter back calculation

	p->Iterm = 0;
	p->e_old = 0;
}

void resetPID(PID* p){
	p->Iterm = 0;
	p->e_old = 0;
}

void update_PID_U_limits(PID* p, float u_min, float u_max){
	p->u_max = u_max;
	p->u_min = u_min;
}


float PID_controller(PID *p, float y, float r)
{
    /* ---------- Errore attuale ---------- */
    float e = r - y;

    float Pterm = p->Kp * e;
    float I_provisional = p->Iterm + p->Ki * p->Tc * e;
    float Dterm = p->Kd / p->Tc * (e - p->e_old);
    p->e_old = e;

    /* ---------- Somma non saturata ---------- */
    float u_unsat = Pterm + I_provisional + Dterm;

    /* ---------- Saturazione ---------- */
    float u_sat = u_unsat;
    if (u_sat > p->u_max) u_sat = p->u_max;
    else if (u_sat < p->u_min) u_sat = p->u_min;

    /* ---------- Back-calculation ---------- */
    float I_corrected = I_provisional + p->Kb * p->Tc * (u_sat - u_unsat);

    /* Limita l’integrale per sicurezza */
    if (I_corrected > p->u_max) I_corrected = p->u_max;
    else if (I_corrected < p->u_min) I_corrected = p->u_min;

    /* Salva l’integrale “buono” */
    p->Iterm = I_corrected;

    /* ---------- Stampa di debug ---------- */
    /*if(DEBUG){
    printf("e: %.6f, u_unsat: %.6f, u_sat: %.6f, "
           "P: %.6f, Iprov: %.6f, Icorr: %.6f, D: %.6f\r\n",
           e, u_unsat, u_sat,
           Pterm, I_provisional, I_corrected, Dterm);


    }*/
    return u_sat;
}



/*
float PID_controller(PID* p, float y, float r){
	float u;
	float newIterm;

	float e = r - y;

	float Pterm = p->Kp *e;
	newIterm = p->Iterm + (p->Ki)*p->Tc*p->e_old;
	float Dterm = (p->Kd/p->Tc)*(e - p->e_old);

	p->e_old = e;

	u = Pterm + newIterm + Dterm;


	if(u > p->u_max){
		u = p->u_max;
	}else if(u < p->u_min){
		u = p->u_min;
	}else{
		p->Iterm = newIterm; //Clapping anti-windup
	}


	//---------------------ANTI WIND-UP BACK CALCULATION---------------------//

	if(newIterm > p->u_max){
		newIterm = p->u_max;
	}
	else if(newIterm < p->u_min){
		newIterm = p->u_min;
	}

	float saturated_u = u;

	if(saturated_u > p->u_max){
		saturated_u = p->u_max;
	}
	else if(saturated_u < p->u_min){
		saturated_u = p->u_min;
	}

	float tempDiff = saturated_u - u;
	float correction = p->Kb * (saturated_u - u) * p->Ki * p->Tc;
	p->Iterm = newIterm + correction;

	u = saturated_u;
	//-----------------------------------------------------------------------//

	if(p->Kb){
		//printf("y: %f, r: %f, u: %f, saturated_u: %f, Pterm: %f, newIterm: %f, Dterm: %f\r\n", y, r, u, saturated_u, Pterm, newIterm, Dterm);
		printf("e: %f, u: %f, Pterm %f, saturated_u - u: %f, newIterm: %f, correction: %f\r\n", e, u, Pterm, tempDiff, newIterm, correction);
	}

	return u;
}

*/
