#ifndef HRV_H
#define HRV_H

#define WIN_SIZE 10

// HRV threshold constants
#define MICROSLEEP_RMSSD_TH 20
#define MICROSLEEP_SDNN_TH 30
#define MICROSLEEP_PNN50_TH 10

typedef struct {
    double rr[WIN_SIZE];
    int count;
    int head;
} RRWindow;

// Public API
void rrwindow_init(RRWindow *w);
void rrwindow_push(RRWindow *w, double val);
void compute_hrv(const RRWindow *w, double *sdnn, double *rmssd, double *pnn50);
int microsleep_detected(double sdnn, double rmssd, double pnn50);

#endif
