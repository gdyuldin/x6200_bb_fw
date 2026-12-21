/* Host test stub: the scheduler's types as App/app_scheduler.h has them, events only as far as the test needs */
#pragma once
typedef enum { APP_SCHED_EV_HOSTLINK_EXT = 0 } AppSchedulerEvent;
typedef void (*AppSchedulerEventFn)(void);
int  App_Scheduler_AddEvent(AppSchedulerEventFn fn, AppSchedulerEvent ev);
void App_Scheduler_Notify(AppSchedulerEvent ev);
