#include "main.h"
#include <string.h>
#include <math.h>

#define DATA_SIZE 4096

#define HPF_SIZE 513
#define LPF_SIZE 1024

#define SINTABLE_LEN 34

double *dataA,*dataB,*dataC;
double *sin_table;
double *cos_table;

const double path_len=1.0;
const double extinction_coeff=3.76;

double result[3];
double ppm;
double PPM[2]= {0};

extern int new_sample_len;


void PR_Prepare()
{
	dataA=(double*)0x20000000;
	dataB=dataA+DATA_SIZE;
	dataC=dataB+DATA_SIZE;
	
	sin_table=dataC+DATA_SIZE;
	cos_table=sin_table+24;
	
	//memset(dataA,0,sizeof(double)*DATA_SIZE);
	//memset(dataB,0,sizeof(double)*DATA_SIZE);
	
	for(int i=0;i<SINTABLE_LEN;i++)
	{
		sin_table[i]=sin(2*3.141592654*i/SINTABLE_LEN);
		cos_table[i]=cos(2*3.141592654*i/SINTABLE_LEN);
	}
}

void PR_Load(uint32_t *buf, int len, int offset)
{
	for(int i=0;i<len;i++)
	{
		double tmp=buf[i];
		
		tmp -= 16777216;
		tmp /= 16777216;


//		tmp-=2147483648;
//		tmp/=2147483648;
//
		dataA[i]=tmp;
	}
	
}

 extern const double hpfc[];

void PR_HPF(double *out, double *in, int len)
{
	memset(out,0,sizeof(double)*HPF_SIZE);
	
	for(int i=HPF_SIZE-1;i<len;i++)
	{
		double tmp=0;
		for(int j=0;j<HPF_SIZE;j++)
		{
			tmp+=hpfc[j]*in[i-j];
		}
		out[i]=tmp;
	}
	
}

void PR_CordicDemod(double *out_I, double *out_Q, double *in, int len)
{
	int s=0;
	
	for(int i=0;i<len;i++)
	{
		double t1=sin_table[s]*in[i];
		double t2=cos_table[s]*in[i];
		
		out_I[i]=t1;
		out_Q[i]=t2;
		
		s++;
		if(s>=SINTABLE_LEN)
		{
			s=0;
		}
	}
}

extern const double lpfc[];

void PR_LPF(double *out, double *in, int len)
{
	memset(out,0,sizeof(double)*LPF_SIZE);
	
	for(int i=LPF_SIZE-1;i<len;i++)
	{
		double tmp=0;
		for(int j=0;j<LPF_SIZE;j++)
		{
			tmp+=lpfc[j]*in[i-j];
		}
		out[i]=tmp;
	}
}

double PR_MagAvg(double *in_I, double *in_Q, int skip, int len)
{
	double sum=0;
	
	for (int i = skip; i < len + skip; i++) 
	{
		double tmp;
		
		tmp=in_I[i]*in_I[i];
		tmp+=in_Q[i]*in_Q[i];
		
		sum+=sqrt(tmp);
		
	}

	sum/=len;
	
	return sum;
}

const int len = 4096;
const int skip = 2000; //2000
const int avg_cnt=1200;//1200

extern uint32_t buf[];

double PR_ChDataProcess(int ch)
{
	PR_Prepare();
	
	PR_Load(buf, len, ch);
	PR_HPF(dataB,dataA,len);
	PR_CordicDemod(dataA,dataC,dataB,len);
	
	PR_LPF(dataB, dataA, len);
	PR_LPF(dataA, dataC, len);
	
	double ret=PR_MagAvg(dataA,dataB,skip,avg_cnt);
	
	return ret;
}

double PR_Absorbance(double ref, double sample, double k)
{
	
	double ab=log10(k*ref/sample);
	
	if(ab<0)
	{
		ab=0;
	}
	else if(ab == NAN){
		ab = 1;
	}
	
	return ab;
}

void PR_Test()
{
	PR_Prepare();
	
	double ref=PR_ChDataProcess(0);
	double sample=PR_ChDataProcess(1);
	
	
	if(fabs(sample)<0.0001)
	{
		sample=1;
	}
	
	double k=1.0;
	
	double ab=log10(k*ref/sample);
	UNUSED(ref);
	UNUSED(sample);
	UNUSED(k);
	UNUSED(ab);
}
double UI_GetPPM(int type, double ab)
{
	double tmp= ab/(path_len*extinction_coeff);

	return tmp;
}

const char *nutrient_name[]=
{
	"NITROGEN",
	"PHOSPHOROUS",
	"POTASSIUM",
	"IRON",
	"CALCIUM",
	"MAGNESIUM",
	"MANGANESE",
	"COPPER",
};

