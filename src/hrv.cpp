#define WIN_SIZE 30
#include<math.h>
#include "hrv.h"
    
#define MICROSLEEP_RMSSD_TH 20
#define MICROSLEEP_SDNN_TH 30
#define MICROSLEEP_PNN50_TH 10

void rrwindow_init(RRWindow *w)  {
     w->count = w->head = 0; }
void rrwindow_push(RRWindow *w, double val)
{
    w->rr[w->head] = val;
    w->head = (w->head + 1) % WIN_SIZE;
    if (w->count < WIN_SIZE) w->count++;
}

static double mean(const double *arr, int n)
{
    double s = 0.0; 
    for (int i = 0; i < n; i++) s += arr[i]; return s / n;
}

static double sd(const double *arr, int n)
{
    double m = mean(arr, n), s = 0.0;
    for (int i = 0; i < n; i++) s += (arr[i] - m) * (arr[i] - m);
    return sqrt(s / n);
}

void compute_hrv(const RRWindow *w, double *sdnn, double *rmssd, double *pnn50)
{
    int n = w->count;
    if (n < 2) { *sdnn = *rmssd = *pnn50 = 0; return; }

    *sdnn = sd(w->rr, n);

    double diff[WIN_SIZE - 1];
    int diff_n = n - 1;
    for (int i = 0; i < diff_n; i++) {
        int idx1 = (w->head - n + i + WIN_SIZE) % WIN_SIZE;
        int idx2 = (idx1 + 1) % WIN_SIZE;
        diff[i] = fabs(w->rr[idx2] - w->rr[idx1]);
    }

    double sumsq = 0.0;
    int over50 = 0;
    for (int i = 0; i < diff_n; i++) {
        sumsq += diff[i] * diff[i];
        if (diff[i] > 50.0) over50++;
    }
    *rmssd = sqrt(sumsq / diff_n);
    *pnn50 = 100.0 * over50 / diff_n;
}

int microsleep_detected(double sdnn, double rmssd, double pnn50)
{
    return (rmssd < MICROSLEEP_RMSSD_TH &&
            sdnn < MICROSLEEP_SDNN_TH &&
            pnn50 < MICROSLEEP_PNN50_TH);
}