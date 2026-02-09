#define ATAN1DIV1     (int16_t)8192
#define ATAN1DIV2     (int16_t)4836
#define ATAN1DIV4     (int16_t)2555
#define ATAN1DIV8     (int16_t)1297
#define ATAN1DIV16    (int16_t)651
#define ATAN1DIV32    (int16_t)326
#define ATAN1DIV64    (int16_t)163
#define ATAN1DIV128   (int16_t)81
#define ATAN1DIV256   (int16_t)41
#define ATAN1DIV512   (int16_t)20
#define ATAN1DIV1024  (int16_t)10
#define ATAN1DIV2048  (int16_t)5
#define ATAN1DIV4096  (int16_t)3
#define ATAN1DIV8192  (int16_t)1

inline static int16_t atan2_CORDIC( int32_t wBemf_alfa_est, int32_t wBemf_beta_est )
{
  static int16_t hAngle;
  int32_t wXi, wYi, wXold;
	if( ( 0 == wBemf_alfa_est )|| ( 0 == wBemf_beta_est ) ){
	    return ( hAngle );
	}
  /*确定象限*/
  if ( wBemf_alfa_est < 0 ){
			if ( wBemf_beta_est < 0 ){              /*三象限,加90度以便移动到 四象限 */
				hAngle = 16384;
				wXi = - ( wBemf_beta_est / 2 );
				wYi = wBemf_alfa_est / 2;
			}else{                                  /*二象限,减去90度以便移动到 一象限 */
				hAngle = -16384;
				wXi = wBemf_beta_est / 2;
				wYi = - ( wBemf_alfa_est / 2 );
			}
  }else{                                      /* 一象限 或 四象限 */
			hAngle = 0;
			wXi = wBemf_alfa_est / 2;
			wYi = wBemf_beta_est / 2;
  }
  wXold = wXi;
  /*开始逐次逼近过程*/
  /*迭代0*/
  if ( wYi < 0 ){      
			hAngle += ATAN1DIV1;
			wXi = wXi - wYi;
			wYi = wXold + wYi;
  }else{               
			hAngle -= ATAN1DIV1;
			wXi = wXi + wYi;
			wYi = -wXold + wYi;
  }
  wXold = wXi;

  /*迭代1*/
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

  /*迭代2*/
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

  /*迭代3*/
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

  /*迭代4*/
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

  /*迭代5*/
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

  /*迭代6*/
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

  /*迭代7*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV128;
			wXi = wXi - wYi / 128;
			wYi = wXold / 128 + wYi;
  }else{
			hAngle -= ATAN1DIV128;
			wXi = wXi + wYi / 128;
			wYi = -wXold / 128 + wYi;
  }
	
  /*迭代8*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV256;
			wXi = wXi - wYi / 256;
			wYi = wXold / 256 + wYi;
  }else{
			hAngle -= ATAN1DIV256;
			wXi = wXi + wYi / 256;
			wYi = -wXold / 256 + wYi;
  }	
	
  /*迭代9*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV512;
			wXi = wXi - wYi / 512;
			wYi = wXold / 512 + wYi;
  }else{
			hAngle -= ATAN1DIV512;
			wXi = wXi + wYi / 512;
			wYi = -wXold / 512 + wYi;
  }	

  /*迭代10*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV1024;
			wXi = wXi - wYi / 1024;
			wYi = wXold / 1024 + wYi;
  }else{
			hAngle -= ATAN1DIV1024;
			wXi = wXi + wYi / 1024;
			wYi = -wXold / 1024 + wYi;
  }
	
  /*迭代11*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV2048;
			wXi = wXi - wYi / 2048;
			wYi = wXold / 2048 + wYi;
  }else{
			hAngle -= ATAN1DIV2048;
			wXi = wXi + wYi / 2048;
			wYi = -wXold / 2048 + wYi;
  }	
	
  /*迭代12*/
  if ( wYi < 0 ){
			hAngle += ATAN1DIV4096;
			wXi = wXi - wYi / 4096;
			wYi = wXold / 4096 + wYi;
  }else{
			hAngle -= ATAN1DIV4096;
			wXi = wXi + wYi / 4096;
			wYi = -wXold / 4096 + wYi;
  }		
	
  /*迭代13*/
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
inline static int16_t STO_CR_ExecuteCORDIC( STO_CR_Handle_t * pHandle, int32_t wBemf_alfa_est, int32_t
                                     wBemf_beta_est )
{
  int16_t hAngle;
  int32_t wXi, wYi, wXold;

  /*Determining quadrant*/
  if ( wBemf_alfa_est < 0 )
  {
    if ( wBemf_beta_est < 0 )
    {
      /*Quadrant III, add 90 degrees so as to move to quadrant IV*/
      hAngle = 16384;
      wXi = - ( wBemf_beta_est / 2 );
      wYi = wBemf_alfa_est / 2;
    }
    else
    {
      /*Quadrant II, subtract 90 degrees so as to move to quadrant I*/
      hAngle = -16384;
      wXi = wBemf_beta_est / 2;
      wYi = - ( wBemf_alfa_est / 2 );
    }
  }
  else
  {
    /* Quadrant I or IV*/
    hAngle = 0;
    wXi = wBemf_alfa_est / 2;
    wYi = wBemf_beta_est / 2;
  }
  wXold = wXi;

  /*begin the successive approximation process*/
  /*iteration0*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV1;
    wXi = wXi - wYi;
    wYi = wXold + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV1;
    wXi = wXi + wYi;
    wYi = -wXold + wYi;
  }
  wXold = wXi;

  /*iteration1*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV2;
    wXi = wXi - wYi / 2;
    wYi = wXold / 2 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV2;
    wXi = wXi + wYi / 2;
    wYi = -wXold / 2 + wYi;
  }
  wXold = wXi;

  /*iteration2*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV4;
    wXi = wXi - wYi / 4;
    wYi = wXold / 4 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV4;
    wXi = wXi + wYi / 4;
    wYi = -wXold / 4 + wYi;
  }
  wXold = wXi;

  /*iteration3*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV8;
    wXi = wXi - wYi / 8;
    wYi = wXold / 8 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV8;
    wXi = wXi + wYi / 8;
    wYi = -wXold / 8 + wYi;
  }
  wXold = wXi;

  /*iteration4*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV16;
    wXi = wXi - wYi / 16;
    wYi = wXold / 16 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV16;
    wXi = wXi + wYi / 16;
    wYi = -wXold / 16 + wYi;
  }
  wXold = wXi;

  /*iteration5*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV32;
    wXi = wXi - wYi / 32;
    wYi = wXold / 32 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV32;
    wXi = wXi + wYi / 32;
    wYi = -wXold / 32 + wYi;
  }
  wXold = wXi;

  /*iteration6*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV64;
    wXi = wXi - wYi / 64;
    wYi = wXold / 64 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV64;
    wXi = wXi + wYi / 64;
    wYi = -wXold / 64 + wYi;
  }
  wXold = wXi;

  /*iteration7*/
  if ( wYi < 0 )
  {
    /*vector is in Quadrant IV*/
    hAngle += ATAN1DIV128;
    wXi = wXi - wYi / 128;
    wYi = wXold / 128 + wYi;
  }
  else
  {
    /*vector is in Quadrant I*/
    hAngle -= ATAN1DIV128;
    wXi = wXi + wYi / 128;
    wYi = -wXold / 128 + wYi;
  }

  return ( -hAngle );
}


