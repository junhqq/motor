/**********************************************************************
* © 2020 Microchip Technology Inc.
*
* SOFTWARE LICENSE AGREEMENT:
* Microchip Technology Incorporated ("Microchip") retains all ownership and 
* intellectual property rights in the code accompanying this message and in all 
* derivatives hereto.  You may use this code, and any derivatives created by 
* any person or entity by or on your behalf, exclusively with Microchip's
* proprietary products.  Your acceptance and/or use of this code constitutes 
* agreement to the terms and conditions of this notice.
*
* CODE ACCOMPANYING THIS MESSAGE IS SUPPLIED BY MICROCHIP "AS IS".  NO 
* WARRANTIES, WHETHER EXPRESS, IMPLIED OR STATUTORY, INCLUDING, BUT NOT LIMITED 
* TO, IMPLIED WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY AND FITNESS FOR A 
* PARTICULAR PURPOSE APPLY TO THIS CODE, ITS INTERACTION WITH MICROCHIP'S 
* PRODUCTS, COMBINATION WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION. 
*
* YOU ACKNOWLEDGE AND AGREE THAT, IN NO EVENT, SHALL MICROCHIP BE LIABLE, WHETHER 
* IN CONTRACT, WARRANTY, TORT (INCLUDING NEGLIGENCE OR BREACH OF STATUTORY DUTY), 
* STRICT LIABILITY, INDEMNITY, CONTRIBUTION, OR OTHERWISE, FOR ANY INDIRECT, SPECIAL, 
* PUNITIVE, EXEMPLARY, INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, FOR COST OR EXPENSE OF 
* ANY KIND WHATSOEVER RELATED TO THE CODE, HOWSOEVER CAUSED, EVEN IF MICROCHIP HAS BEEN 
* ADVISED OF THE POSSIBILITY OR THE DAMAGES ARE FORESEEABLE.  TO THE FULLEST EXTENT 
* ALLOWABLE BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS IN ANY WAY RELATED TO 
* THIS CODE, SHALL NOT EXCEED THE PRICE YOU PAID DIRECTLY TO MICROCHIP SPECIFICALLY TO 
* HAVE THIS CODE DEVELOPED.
*
* You agree that you are solely responsible for testing the code and 
* determining its suitability.  Microchip has no obligation to modify, test, 
* certify, or support the code.
*
******************************************************************************/
 /**********************************************************************
 *      Code Description                                               *
 *                                                                     *
 *  This file implements a slide mode observer. This observer is used  *
 *  to estimate rotor position and speed. Rotor position, Theta, is    *
 *  then compensated from phase delays introduced by the filters       *
 *                                                                     *
 **********************************************************************/

#include "general.h"
#include "smcpos.h"
#include "math.h"

MOTOR_ESTIM_PARM_T motorParm;
 SMC smc1 = SMC_DEFAULTS;//extern
ESTIM_PARM_T estimator;
uint16_t  trans_counter = 0;
int16_t PrevTheta = 0;
//int16_t AccumTheta = 0;
int32_t AccumTheta = 0;

uint16_t AccumThetaCnt = 0;
int16_t Theta_error = 0;
uint8_t OpenLoop = 1;
volatile int16_t thetaElectrical = 0;
inline int16_t __builtin_divsd(const int32_t num, const int16_t den)
{
	return (num/den);
}

inline int32_t  __builtin_mulss(const int32_t num, const int16_t den)
{
	return (num*den);
}
//inline int16_t abs_override(int16_t den)


inline static int16_t atan2_CORDIC( int32_t wBemf_alfa_est, int32_t wBemf_beta_est )
{
  static int16_t hAngle;
  int32_t wXi, wYi, wXold;
	if( ( 0 == wBemf_alfa_est )|| ( 0 == wBemf_beta_est ) ){
	    return ( hAngle );
	}
  /*È·¶¨ÏóÏÞ*/
  if ( wBemf_alfa_est < 0 ){
			if ( wBemf_beta_est < 0 ){              /*ÈýÏóÏÞ,¼Ó90¶ÈÒÔ±ãÒÆ¶¯µ½ ËÄÏóÏÞ */
				hAngle = 16384;
				wXi = - ( wBemf_beta_est / 2 );
				wYi = wBemf_alfa_est / 2;
			}else{                                  /*¶þÏóÏÞ,¼õÈ¥90¶ÈÒÔ±ãÒÆ¶¯µ½ Ò»ÏóÏÞ */
				hAngle = -16384;
				wXi = wBemf_beta_est / 2;
				wYi = - ( wBemf_alfa_est / 2 );
			}
  }else{                                      /* Ò»ÏóÏÞ »ò ËÄÏóÏÞ */
			hAngle = 0;
			wXi = wBemf_alfa_est / 2;
			wYi = wBemf_beta_est / 2;
  }
  wXold = wXi;
  /*¿ªÊ¼Öð´Î±Æ½ü¹ý³Ì*/
  /*µü´ú0*/
  if ( wYi < 0 ){      
			hAngle += ATAN1DIV1;
			wXi = wXi - wYi;//´óµÄ¼õÈ¥Ð¡µÄ£¬
			wYi = wXold + wYi;
  }else{               
			hAngle -= ATAN1DIV1;
			wXi = wXi + wYi;
			wYi = -wXold + wYi;
  }
  wXold = wXi;

  /*µü´ú1*/
  if ( wYi < 0 ){ 
			hAngle += ATAN1DIV2;
			wXi = wXi - wYi / 2;
			wYi = wXold / 2 + wYi;
  }else{  
			hAngle -= ATAN1DIV2;
			wXi = wXi + wYi / 2;
			wYi = -wXold / 2 + wYi;
  }
  wXold = wXi;

  /*µü´ú2*/
  if ( wYi < 0 ){ 
			hAngle += ATAN1DIV4;
			wXi = wXi - wYi / 4;
			wYi = wXold / 4 + wYi;
  }else{       
			hAngle -= ATAN1DIV4;
			wXi = wXi + wYi / 4;
			wYi = -wXold / 4 + wYi;
  }
  wXold = wXi;

  /*µü´ú3*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV8;
			wXi = wXi - wYi / 8;
			wYi = wXold / 8 + wYi;
  }else{
			hAngle -= ATAN1DIV8;
			wXi = wXi + wYi / 8;
			wYi = -wXold / 8 + wYi;
  }
  wXold = wXi;

  /*µü´ú4*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV16;
			wXi = wXi - wYi / 16;
			wYi = wXold / 16 + wYi;
  }else{
			hAngle -= ATAN1DIV16;
			wXi = wXi + wYi / 16;
			wYi = -wXold / 16 + wYi;
  }
  wXold = wXi;

  /*µü´ú5*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV32;
			wXi = wXi - wYi / 32;
			wYi = wXold / 32 + wYi;
  }else{
			hAngle -= ATAN1DIV32;
			wXi = wXi + wYi / 32;
			wYi = -wXold / 32 + wYi;
  }
  wXold = wXi;

  /*µü´ú6*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV64;
			wXi = wXi - wYi / 64;
			wYi = wXold / 64 + wYi;
  }else{
			hAngle -= ATAN1DIV64;
			wXi = wXi + wYi / 64;
			wYi = -wXold / 64 + wYi;
  }
  wXold = wXi;

  /*µü´ú7*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV128;
			wXi = wXi - wYi / 128;
			wYi = wXold / 128 + wYi;
  }else{
			hAngle -= ATAN1DIV128;
			wXi = wXi + wYi / 128;
			wYi = -wXold / 128 + wYi;
  }
	
  /*µü´ú8*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV256;
			wXi = wXi - wYi / 256;
			wYi = wXold / 256 + wYi;
  }else{
			hAngle -= ATAN1DIV256;
			wXi = wXi + wYi / 256;
			wYi = -wXold / 256 + wYi;
  }	
	
  /*µü´ú9*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV512;
			wXi = wXi - wYi / 512;
			wYi = wXold / 512 + wYi;
  }else{
			hAngle -= ATAN1DIV512;
			wXi = wXi + wYi / 512;
			wYi = -wXold / 512 + wYi;
  }	

  /*µü´ú10*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV1024;
			wXi = wXi - wYi / 1024;
			wYi = wXold / 1024 + wYi;
  }else{
			hAngle -= ATAN1DIV1024;
			wXi = wXi + wYi / 1024;
			wYi = -wXold / 1024 + wYi;
  }
	
  /*µü´ú11*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV2048;
			wXi = wXi - wYi / 2048;
			wYi = wXold / 2048 + wYi;
  }else{
			hAngle -= ATAN1DIV2048;
			wXi = wXi + wYi / 2048;
			wYi = -wXold / 2048 + wYi;
  }	
	
  /*µü´ú12*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV4096;
			wXi = wXi - wYi / 4096;
			wYi = wXold / 4096 + wYi;
  }else{
			hAngle -= ATAN1DIV4096;
			wXi = wXi + wYi / 4096;
			wYi = -wXold / 4096 + wYi;
  }		
	
  /*µü´ú13*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV8192;
			wXi = wXi - wYi / 8192;
			wYi = wXold / 8192 + wYi;
  }else{
			hAngle -= ATAN1DIV8192;
			wXi = wXi + wYi / 8192;
			wYi = -wXold / 8192 + wYi;
  }		
	
	
  return ( hAngle );
}
void SMCInit(SMC *s)
{
    //                R * Ts
    // Fsmopos = 1 - --------
    //                  L
    //            Ts
    // Gsmopos = ----
    //            L
    // Ts = Sampling Period. If sampling at PWM, Ts = 50 us
    // R = Phase Resistance. If not provided by motor datasheet,
    //     measure phase to phase resistance with multimeter, and
    //     divide over two to get phase resistance. If 4 Ohms are
    //     measured from phase to phase, then R = 2 Ohms
    // L = Phase inductance. If not provided by motor datasheet,
    //     measure phase to phase inductance with multimeter, and
    //     divide over two to get phase inductance. If 2 mH are
    //     measured from phase to phase, then L = 1 mH
    motorParm.qLsDtBase = NORM_LSDTBASE;
    motorParm.qLsDt = motorParm.qLsDtBase;
    motorParm.qRs = NORM_RS;

	if (((int32_t)motorParm.qRs<<NORM_RS_SCALINGFACTOR) >= ((int32_t)motorParm.qLsDt<<NORM_LSDTBASE_SCALINGFACTOR))

		s->Fsmopos = Q15(0.0);
	else
		s->Fsmopos = (0x7FFF - __builtin_divsd(((int32_t)motorParm.qRs<<(15+NORM_RS_SCALINGFACTOR-NORM_LSDTBASE_SCALINGFACTOR)),motorParm.qLsDt));

    if (((int32_t)motorParm.qLsDt<<NORM_LSDTBASE_SCALINGFACTOR)<32767)
		s->Gsmopos = 0x7FFF;
	else
		s->Gsmopos = __builtin_divsd(((int32_t)0x7FFF<<(15-NORM_LSDTBASE_SCALINGFACTOR)),motorParm.qLsDt);

	s->Kslide = Q15(SMCGAIN);
	s->MaxSMCError = Q15(MAXLINEARSMC);
	//ÕâÀïÎªÊ²Ã´ÕâÑùËã£¿ËÙ¶ÈÂË²¨ÓÃµÄÒ»½×ÂË²¨ÏµÊýbelta£¬y = alfa*y + belta*x;
	//ENDSPEED_ELECTR END_SPEED_RPM*NOPOLESPAIRS = 500*7=3500,//THETA_FILTER_CNST = 2*pi/60*Ts*32768*32768 = 5622.
	s->FiltOmCoef = (int16_t)(__builtin_mulss(ENDSPEED_ELECTR,THETA_FILTER_CNST)>>15);// = 600
	return;
}

inline void SMC_Position_Estimation_Inline (SMC* s)
{
    int16_t Kslf_min;
    //PUSHCORCON();
	/*
	CORCONbits.SATA = 1;
	CORCONbits.SATB = 1;
	CORCONbits.ACCSAT = 1;
	
	*/

    CalcEstI();

	// Sliding control calculator
    // Sliding control filter -> back EMF calculator
	// s->Ealpha = s->Ealpha + s->Kslf * s->Zalpha -
	//						   s->Kslf * s->Ealpha
	// s->Ebeta = s->Ebeta + s->Kslf * s->Zbeta -
	//						 s->Kslf * s->Ebeta
	// s->EalphaFinal = s->EalphaFinal + s->KslfFinal * s->Ealpha
	//								   - s->KslfFinal * s->EalphaFinal
	// s->EbetaFinal = s->EbetaFinal + s->KslfFinal * s->Ebeta
	//								 - s->KslfFinal * s->EbetaFinal
	CalcBEMF();

//    s->Theta = atan2CORDIC(s->EalphaFinal,s->EbetaFinal);
	s->Theta = atan2_CORDIC(s->EalphaFinal,(s->EbetaFinal));
    //s->Theta = Q15(atan2(-s->EalphaFinal,s->EbetaFinal)/_PI);
	
//    AccumTheta += s->Theta - PrevTheta;//¼ÆËã½Ç¶È±ä»¯Á¿
	if(s->Theta<PrevTheta)//µ±Õý×ªÊ±£¬½Ç¶ÈÒç³ö´¦Àí
	{
		AccumTheta += (uint16_t)(s->Theta) - (uint16_t)PrevTheta;
	}
	else
	{
    AccumTheta += s->Theta - PrevTheta;
	}
	PrevTheta = s->Theta;

	AccumThetaCnt++;
	if (AccumThetaCnt == IRP_PERCALC)//IRP_PERCALC == 20 20´Î¼ÆËãÒ»´ÎËÙ¶È£¬ÕâÀïÃæÒ²¿ÉÒÔÊ¹ÓÃpll¼ÆËã°É¡£
	{
        //                    AccumThetaCnt * 60
        // eRPM = -----------------------------
        //               SpeedLoopTime * 65535
        //           eRPM * 2
        // RPM = ------------
        //               P
        //        For example:
        //    AccumThetaCnt = 16384
        //    SpeedLoopTime = 0.001
        //Then:
        //    Speed in eRPM is 15000 and RPM is 3000RPM
        //
        //                                   60
        // SMO_SPEED_EST_MULTIPLIER = -------------------------
        //                              SpeedLoopTime * 65535
        //¼ÆËãËÙ¶È ÕâÀïÃæ×î´óËÙ¶ÈÊÇ¶àÉÙ²»»áÒç³ö£¿
		//SMO_SPEED_EST_MULTIPLIER = Q15(0.9155273) = 30000£¬2^31 / 30000 = 71582.78    71582.78/20 = 3579.1 speed_max = 3579/65536/ts*60 = 1092*60 = 65536erpm = 9362rpm
        //s->Omega = (int32_t)(__builtin_mulss(AccumTheta,SMO_SPEED_EST_MULTIPLIER)>>15);
		//ÎªÁËÊÊÓ¦¸ü´óµÄ×ªËÙ,¸ÄÎªlonglongÐÍ¼ÆËã£¬ÕâÑùµÄ»°£¬speed_max = 65536erpm * 2^32;
		s->Omega = (int32_t)(((long long)(AccumTheta)*SMO_SPEED_EST_MULTIPLIER)>>15);
		AccumThetaCnt = 0;
		AccumTheta = 0;
	}
    trans_counter++;
    if ( trans_counter == TRANSITION_STEPS) trans_counter = 0;
		//Ò»½×ÂË²¨ FiltOmCoef == 600,delta_speed = 2^31/600 == 3579139erpm == 511305rpm,²»»áÒç³ö¡£
    s->OmegaFltred = s->OmegaFltred +(__builtin_mulss(s->FiltOmCoef,(s->Omega-s->OmegaFltred))>>15);
	//ÂË²¨ÏµÊý¼ÆËã£¬×ÔÊÊÓ¦£¬2^31/5622 = 381978erpm = 54568rpm,²»»áÒç³ö,
	//µ±ËÙ¶ÈÎª27305.8rpm s->KslfÒç³ö
		if(s->OmegaFltred>175000)//175000 = 25000*7£¬·ÀÖ¹s->KslfÒç³ö
		{
			s->OmegaFltred=175000;
		}
    s->Kslf = s->KslfFinal = (int16_t)(__builtin_mulss(s->OmegaFltred,THETA_FILTER_CNST)>>15);//1.2/rpm

	// Since filter coefficients are dynamic, we need to make sure we have a minimum
	// so we define the lowest operation speed as the lowest filter coefficient 2*pi/60*Ts*32768*3500
    Kslf_min = (int16_t)(__builtin_mulss(ENDSPEED_ELECTR,THETA_FILTER_CNST)>>15);//ÕâÀïÊÇ¶ÔÓ¦Õâ¿ª»·×î´óËÙ¶È£¬ÒâË¼ÊÇÈç¹ûÔÚ¿ª»·ËÙ¶ÈÏÂ£¬²»ÐèÒª×ÔÊÊÓ¦ÂË²¨¡£
	if (s->Kslf < Kslf_min)
	{
		s->Kslf = Kslf_min;
		s->KslfFinal = s->Kslf;
	}
	s->ThetaOffset = CONSTANT_PHASE_SHIFT;//²¹³¥90¶È
	s->Theta = s->Theta + s->ThetaOffset;
    s->Kslide = Q15(SMCGAIN);



	//if ( (abs(Theta_error) > _0_05DEG)&&(trans_counter == 0))
	if(OpenLoop==0)//??
	{
		if ( ((Theta_error>0?Theta_error:(-Theta_error)) > _0_05DEG)&&(trans_counter == 0))
		{
			if (Theta_error < 0)
				Theta_error += _0_05DEG;
			else
				Theta_error -= _0_05DEG;
		}  	
	}

//        if (OpenLoop == 1)
//        {
//            /* the angle is given by park parameter */
//            thetaElectrical = hElAngle;
//        }
//        else
        {
						thetaElectrical = smc1.Theta + Theta_error;
//											thetaElectrical = smc1.Theta;

		}
    //POPCORCON();
    return;
}

void CalcEstI()
{
    int16_t temp_int1,temp_int2,temp_int3;
    temp_int1 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Valpha)>>15);
    temp_int2 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Ealpha)>>15);
    temp_int3 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Zalpha)>>15);

    temp_int1 = temp_int1 - temp_int2;
    temp_int1 = temp_int1 - temp_int3;
    smc1.EstIalpha = temp_int1 + (int16_t)(__builtin_mulss(smc1.Fsmopos,smc1.EstIalpha)>>15);

    temp_int1 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Vbeta)>>15);
    temp_int2 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Ebeta)>>15);
    temp_int3 = (int16_t) (__builtin_mulss(smc1.Gsmopos,smc1.Zbeta)>>15);

    temp_int1 = temp_int1 - temp_int2;
    temp_int1 = temp_int1 - temp_int3;
    smc1.EstIbeta = temp_int1 + (int16_t)(__builtin_mulss(smc1.Fsmopos,smc1.EstIbeta)>>15);

    smc1.IalphaError = smc1.EstIalpha - smc1.Ialpha;
    smc1.IbetaError  = smc1.EstIbeta - smc1.Ibeta;
		//exp(1);
    if( _Q15abs(smc1.IalphaError)<smc1.MaxSMCError)
    {
        		// s->Zalpha = (s->Kslide * s->IalphaError) / s->MaxSMCError
		// If we are in the linear range of the slide mode controller,
		// then correction factor Zalpha will be proportional to the
		// error (Ialpha - EstIalpha) and slide mode gain, Kslide.
		CalcZalpha();
    }
    else if(smc1.IalphaError>0)
    {
        smc1.Zalpha = smc1.Kslide;
    }
    else
    {
        smc1.Zalpha = -smc1.Kslide;
    }
    if( _Q15abs(smc1.IbetaError)<smc1.MaxSMCError)
    {
		CalcZbeta();
    }
    else if(smc1.IbetaError>0)
    {
        smc1.Zbeta = smc1.Kslide;
    }
    else
    {
        smc1.Zbeta = -smc1.Kslide;
    }
}

void CalcZalpha()
{
    int32_t temp_int;
    temp_int = __builtin_mulss(smc1.Kslide,smc1.IalphaError);
    smc1.Zalpha = __builtin_divsd(temp_int,smc1.MaxSMCError);
}

void CalcZbeta()
{
    int32_t temp_int;
    temp_int = __builtin_mulss(smc1.Kslide,smc1.IbetaError);
    smc1.Zbeta = __builtin_divsd(temp_int,smc1.MaxSMCError);
}

void CalcBEMF()
{
    int16_t temp_int1,temp_int2;
    temp_int1 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Zalpha)>>15);//²»»áÒç³ö£¬¶¼ÊÇÁ½¸öint16Ïà³Ë£¬²»»á´óÓÚint32
    temp_int2 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Ealpha)>>15);
    temp_int1 = temp_int1 - temp_int2;
    smc1.Ealpha = smc1.Ealpha + temp_int1;
    temp_int1 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Ealpha)>>15);
    temp_int2 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.EalphaFinal)>>15);
    temp_int1 = temp_int1 - temp_int2;
    smc1.EalphaFinal = smc1.EalphaFinal + temp_int1;

    temp_int1 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Zbeta)>>15);
    temp_int2 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Ebeta)>>15);
    temp_int1 = temp_int1 - temp_int2;
    smc1.Ebeta = smc1.Ebeta + temp_int1;
    temp_int1 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.Ebeta)>>15);
    temp_int2 = (int16_t)(__builtin_mulss(smc1.Kslf,smc1.EbetaFinal)>>15);
    temp_int1 = temp_int1 - temp_int2;
    smc1.EbetaFinal = smc1.EbetaFinal + temp_int1;
}
