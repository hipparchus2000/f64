/*
 * FreeRTOS on F64 -- demo and self-test.
 *
 * Boots, creates test tasks exercising queues, binary/counting
 * semaphores, a mutex, software timers, task notifications,
 * vTaskDelayUntil, preemption/time-slicing and heap accounting,
 * measures context-switch cost in mtime units (instructions in the
 * emulator), prints PASS/FAIL per test, then starts the DOS shell
 * task and the network loopback test and idles.  The test harness
 * (test/run_test.sh) drives the shell over --uart-in and checks the
 * transcript.
 *
 * SPDX-License-Identifier: MIT
 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"
#include "event_groups.h"
#include "console.h"
#include "dos_shell.h"
#include "net_test.h"
#include <string.h>

extern volatile uint64_t ullPortTickInterrupts;
extern volatile uint64_t ullPortYieldTraps;
extern volatile uint64_t ullPortExternalInterrupts;
extern volatile uint64_t ullPortMissedTicks;
extern uint64_t ullPortRunTimeCounter( void );
extern void f64_halt( void ) __attribute__( ( noreturn ) );

static int xFailures = 0;
#define CHECK( name, cond ) \
    do { \
        if( cond ) { vConsolePrintf( "PASS %s\n", name ); } \
        else { vConsolePrintf( "FAIL %s (line %d)\n", name, __LINE__ ); xFailures++; } \
    } while( 0 )

/*-----------------------------------------------------------*/
/* Hooks                                                     */
/*-----------------------------------------------------------*/
void vAssertCalled( const char * pcFile, unsigned long ulLine )
{
    taskDISABLE_INTERRUPTS();
    vConsolePrintf( "\nASSERT FAILED %s:%lu\n", pcFile, ulLine );
    f64_halt();
}

void vApplicationMallocFailedHook( void )
{
    taskDISABLE_INTERRUPTS();
    vConsolePuts( "\nMALLOC FAILED\n" );
    f64_halt();
}

void vApplicationStackOverflowHook( TaskHandle_t xTask, char * pcTaskName )
{
    ( void ) xTask;
    taskDISABLE_INTERRUPTS();
    vConsolePrintf( "\nSTACK OVERFLOW in %s\n", pcTaskName );
    f64_halt();
}

/* Static allocation for idle/timer tasks (configSUPPORT_STATIC_ALLOCATION). */
void vApplicationGetIdleTaskMemory( StaticTask_t ** ppxIdleTaskTCBBuffer,
                                    StackType_t ** ppxIdleTaskStackBuffer,
                                    configSTACK_DEPTH_TYPE * pulIdleTaskStackSize )
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t xIdleTaskStack[ configMINIMAL_STACK_SIZE ];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = xIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory( StaticTask_t ** ppxTimerTaskTCBBuffer,
                                     StackType_t ** ppxTimerTaskStackBuffer,
                                     configSTACK_DEPTH_TYPE * pulTimerTaskStackSize )
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t xTimerTaskStack[ configTIMER_TASK_STACK_DEPTH ];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = xTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}

void vApplicationIdleHook( void )
{
    /* Sleep until the next interrupt.  In the emulator WFI
     * fast-forwards mtime to the next timer compare, so an idle
     * system does not burn host CPU; on hardware it clock-gates. */
    __asm volatile ( "wfi" );
}

/*-----------------------------------------------------------*/
/* Test 1: queue producer/consumer                           */
/*-----------------------------------------------------------*/
#define QUEUE_ITEMS 1000
static QueueHandle_t xTestQueue;
static volatile uint32_t ulQueueChecksum = 0;
static volatile int xQueueDone = 0;

static void vProducerTask( void * pv )
{
    uint32_t i;
    ( void ) pv;
    for( i = 0; i < QUEUE_ITEMS; i++ )
    {
        xQueueSend( xTestQueue, &i, portMAX_DELAY );
    }
    vTaskDelete( NULL );
}

static void vConsumerTask( void * pv )
{
    uint32_t i, ulVal, ulSum = 0;
    ( void ) pv;
    for( i = 0; i < QUEUE_ITEMS; i++ )
    {
        xQueueReceive( xTestQueue, &ulVal, portMAX_DELAY );
        if( ulVal != i )
        {
            ulSum = 0xDEADBEEF;
            break;
        }
        ulSum += ulVal;
    }
    ulQueueChecksum = ulSum;
    xQueueDone = 1;
    vTaskDelete( NULL );
}

/*-----------------------------------------------------------*/
/* Test 2: mutex-protected counter                           */
/*-----------------------------------------------------------*/
static SemaphoreHandle_t xTestMutex;
static volatile uint32_t ulMutexCounter = 0;
static volatile int xMutexDone = 0;
#define MUTEX_ITERS 20000

static void vMutexTask( void * pv )
{
    int i;
    ( void ) pv;
    for( i = 0; i < MUTEX_ITERS; i++ )
    {
        xSemaphoreTake( xTestMutex, portMAX_DELAY );
        ulMutexCounter++;
        xSemaphoreGive( xTestMutex );
    }
    taskENTER_CRITICAL();
    xMutexDone++;
    taskEXIT_CRITICAL();
    vTaskDelete( NULL );
}

/*-----------------------------------------------------------*/
/* Test 3: software timers                                   */
/*-----------------------------------------------------------*/
static volatile int xPeriodicTimerCount = 0;
static volatile int xOneShotTimerCount = 0;
static volatile TickType_t xPeriodicLastTick = 0;
static volatile TickType_t xPeriodicMaxGap = 0;

static void vPeriodicTimerCb( TimerHandle_t xTimer )
{
    TickType_t xNow = xTaskGetTickCount();
    ( void ) xTimer;
    if( xPeriodicLastTick != 0 )
    {
        TickType_t xGap = xNow - xPeriodicLastTick;
        if( xGap > xPeriodicMaxGap )
        {
            xPeriodicMaxGap = xGap;
        }
    }
    xPeriodicLastTick = xNow;
    xPeriodicTimerCount++;
}

static void vOneShotTimerCb( TimerHandle_t xTimer )
{
    ( void ) xTimer;
    xOneShotTimerCount++;
}

/*-----------------------------------------------------------*/
/* Test 4: preemption / time slicing between equal priorities */
/*-----------------------------------------------------------*/
static volatile uint32_t ulSpinA = 0, ulSpinB = 0;
static volatile int xSpinStop = 0;

static void vSpinTask( void * pv )
{
    volatile uint32_t * pul = ( volatile uint32_t * ) pv;
    while( !xSpinStop )
    {
        ( *pul )++;
    }
    vTaskDelete( NULL );
}

/*-----------------------------------------------------------*/
/* Test 5: context-switch cost (semaphore ping-pong)         */
/*-----------------------------------------------------------*/
static SemaphoreHandle_t xPingSem, xPongSem;
static volatile int xPingPongDone = 0;
#define PINGPONG_ROUNDS 2000

static void vPongTask( void * pv )
{
    int i;
    ( void ) pv;
    for( i = 0; i < PINGPONG_ROUNDS; i++ )
    {
        xSemaphoreTake( xPingSem, portMAX_DELAY );
        xSemaphoreGive( xPongSem );
    }
    xPingPongDone = 1;
    vTaskDelete( NULL );
}

/*-----------------------------------------------------------*/
/* Test 6: task notification + delay-until                   */
/*-----------------------------------------------------------*/
static TaskHandle_t xNotifyTaskHandle = NULL;
static volatile uint32_t ulNotifyValue = 0;
static volatile TickType_t xDelayUntilMaxJitter = 0;

static void vNotifyTask( void * pv )
{
    TickType_t xLastWake;
    int i;
    ( void ) pv;
    ulNotifyValue = ulTaskNotifyTake( pdTRUE, portMAX_DELAY );
    xLastWake = xTaskGetTickCount();
    for( i = 0; i < 20; i++ )
    {
        TickType_t xBefore = xLastWake;
        vTaskDelayUntil( &xLastWake, pdMS_TO_TICKS( 10 ) );
        TickType_t xJitter = xTaskGetTickCount() - ( xBefore + pdMS_TO_TICKS( 10 ) );
        if( xJitter > xDelayUntilMaxJitter )
        {
            xDelayUntilMaxJitter = xJitter;
        }
    }
    vTaskDelete( NULL );
}

/*-----------------------------------------------------------*/
static void vSupervisorTask( void * pv )
{
    ( void ) pv;
    vConsolePrintf( "FreeRTOS on F64: kernel %s, tick %d Hz, heap %lu bytes\n",
                    tskKERNEL_VERSION_NUMBER, configTICK_RATE_HZ,
                    ( unsigned long ) xPortGetFreeHeapSize() );

    /* Queue test. */
    xTestQueue = xQueueCreate( 16, sizeof( uint32_t ) );
    xTaskCreate( vProducerTask, "producer", 1024, NULL, 3, NULL );
    xTaskCreate( vConsumerTask, "consumer", 1024, NULL, 4, NULL );
    while( !xQueueDone )
    {
        vTaskDelay( pdMS_TO_TICKS( 5 ) );
    }
    CHECK( "queue 1000 items in order, checksum",
           ulQueueChecksum == ( QUEUE_ITEMS - 1 ) * QUEUE_ITEMS / 2 );

    /* Mutex test. */
    xTestMutex = xSemaphoreCreateMutex();
    xTaskCreate( vMutexTask, "mutexA", 1024, NULL, 3, NULL );
    xTaskCreate( vMutexTask, "mutexB", 1024, NULL, 3, NULL );
    while( xMutexDone < 2 )
    {
        vTaskDelay( pdMS_TO_TICKS( 5 ) );
    }
    CHECK( "mutex counter exact (2 x 20000)", ulMutexCounter == 2 * MUTEX_ITERS );

    /* Counting semaphore: give 3 from here, take 3 in a task. */
    {
        SemaphoreHandle_t xCount = xSemaphoreCreateCounting( 10, 0 );
        int i, xOk = 1;
        for( i = 0; i < 3; i++ )
        {
            xSemaphoreGive( xCount );
        }
        for( i = 0; i < 3; i++ )
        {
            if( xSemaphoreTake( xCount, 0 ) != pdTRUE )
            {
                xOk = 0;
            }
        }
        if( xSemaphoreTake( xCount, 0 ) == pdTRUE )
        {
            xOk = 0;
        }
        CHECK( "counting semaphore", xOk );
        vSemaphoreDelete( xCount );
    }

    /* Software timers: periodic 10 ticks, one-shot 25 ticks. */
    {
        TimerHandle_t xPeriodic = xTimerCreate( "periodic", pdMS_TO_TICKS( 10 ),
                                                pdTRUE, NULL, vPeriodicTimerCb );
        TimerHandle_t xOneShot = xTimerCreate( "oneshot", pdMS_TO_TICKS( 25 ),
                                               pdFALSE, NULL, vOneShotTimerCb );
        xTimerStart( xPeriodic, 0 );
        xTimerStart( xOneShot, 0 );
        vTaskDelay( pdMS_TO_TICKS( 105 ) );
        xTimerStop( xPeriodic, 0 );
        vConsolePrintf( "timers: periodic fired %d times, max gap %llu ticks, one-shot %d\n",
                        xPeriodicTimerCount,
                        ( unsigned long long ) xPeriodicMaxGap,
                        xOneShotTimerCount );
        CHECK( "periodic software timer (10 ticks, ~10 fires)",
               xPeriodicTimerCount >= 9 && xPeriodicTimerCount <= 11 &&
               xPeriodicMaxGap <= 12 );
        CHECK( "one-shot software timer fired once", xOneShotTimerCount == 1 );
        xTimerDelete( xPeriodic, 0 );
        xTimerDelete( xOneShot, 0 );
    }

    /* Notification + delay-until. */
    xTaskCreate( vNotifyTask, "notify", 1024, NULL, 3, &xNotifyTaskHandle );
    vTaskDelay( pdMS_TO_TICKS( 10 ) );
    xTaskNotifyGive( xNotifyTaskHandle );
    xTaskNotifyGive( xNotifyTaskHandle );
    xTaskNotifyGive( xNotifyTaskHandle );
    vTaskDelay( pdMS_TO_TICKS( 250 ) );
    vConsolePrintf( "notify value %lu, delay-until max jitter %llu ticks\n",
                    ( unsigned long ) ulNotifyValue,
                    ( unsigned long long ) xDelayUntilMaxJitter );
    CHECK( "task notification count", ulNotifyValue == 3 );
    CHECK( "vTaskDelayUntil period 10 ticks, jitter <= 1 tick",
           xDelayUntilMaxJitter <= 1 );

    /* Preemption/time-slicing: two equal-priority spinners must
     * both make progress while this higher-priority task delays. */
    xTaskCreate( vSpinTask, "spinA", 1024, ( void * ) &ulSpinA, 2, NULL );
    xTaskCreate( vSpinTask, "spinB", 1024, ( void * ) &ulSpinB, 2, NULL );
    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    xSpinStop = 1;
    vTaskDelay( pdMS_TO_TICKS( 10 ) );
    vConsolePrintf( "time-slicing: spinA %lu spinB %lu iterations in 100 ticks\n",
                    ( unsigned long ) ulSpinA, ( unsigned long ) ulSpinB );
    CHECK( "equal-priority time slicing (both progressed)",
           ulSpinA > 1000 && ulSpinB > 1000 );

    /* Context-switch cost: semaphore ping-pong, 2 switches/round. */
    {
        uint64_t ullStart, ullElapsed;
        int i;
        xPingSem = xSemaphoreCreateBinary();
        xPongSem = xSemaphoreCreateBinary();
        xTaskCreate( vPongTask, "pong", 1024, NULL, 4, NULL );
        vTaskDelay( pdMS_TO_TICKS( 5 ) );
        ullStart = ullPortRunTimeCounter();
        for( i = 0; i < PINGPONG_ROUNDS; i++ )
        {
            xSemaphoreGive( xPingSem );
            xSemaphoreTake( xPongSem, portMAX_DELAY );
        }
        ullElapsed = ullPortRunTimeCounter() - ullStart;
        while( !xPingPongDone )
        {
            vTaskDelay( 1 );
        }
        vConsolePrintf( "context switch: %d rounds (%d switches) in %llu mtime units"
                        " = %llu units/switch (emulator: instructions)\n",
                        PINGPONG_ROUNDS, 2 * PINGPONG_ROUNDS,
                        ( unsigned long long ) ullElapsed,
                        ( unsigned long long ) ( ullElapsed / ( 2 * PINGPONG_ROUNDS ) ) );
        CHECK( "semaphore ping-pong completed", xPingPongDone == 1 );
    }

    /* Heap accounting. */
    {
        size_t uxFreeBefore = xPortGetFreeHeapSize();
        void * pvBlock = pvPortMalloc( 10000 );
        size_t uxFreeDuring = xPortGetFreeHeapSize();
        vPortFree( pvBlock );
        size_t uxFreeAfter = xPortGetFreeHeapSize();
        vConsolePrintf( "heap: free before %lu, during 10K alloc %lu, after free %lu,"
                        " minimum ever %lu\n",
                        ( unsigned long ) uxFreeBefore,
                        ( unsigned long ) uxFreeDuring,
                        ( unsigned long ) uxFreeAfter,
                        ( unsigned long ) xPortGetMinimumEverFreeHeapSize() );
        CHECK( "heap_4 alloc/free accounting",
               pvBlock != NULL && uxFreeDuring < uxFreeBefore &&
               uxFreeAfter == uxFreeBefore );
    }

    vConsolePrintf( "port counters: tick interrupts %llu, yield traps %llu,"
                    " external interrupts %llu, missed ticks %llu, tick count %llu\n",
                    ( unsigned long long ) ullPortTickInterrupts,
                    ( unsigned long long ) ullPortYieldTraps,
                    ( unsigned long long ) ullPortExternalInterrupts,
                    ( unsigned long long ) ullPortMissedTicks,
                    ( unsigned long long ) xTaskGetTickCount() );
    CHECK( "tick interrupt running, no missed ticks",
           ullPortTickInterrupts > 100 && ullPortMissedTicks == 0 );

    /* Network loopback test (lwIP or stub -- see net_test.c). */
    xFailures += xNetLoopbackTest();

    if( xFailures == 0 )
    {
        vConsolePuts( "ALL TESTS PASSED\n" );
    }
    else
    {
        vConsolePrintf( "%d TEST(S) FAILED\n", xFailures );
    }

    /* DOS shell task; supervisor then just reports stack usage. */
    xTaskCreate( vDosShellTask, "dos-shell", 2048, NULL, 2, NULL );
    vConsolePrintf( "supervisor stack high-water free: %lu words\n",
                    ( unsigned long ) uxTaskGetStackHighWaterMark( NULL ) );
    vConsolePuts( "READY\n" );
    vTaskDelete( NULL );
}

int main( void )
{
    vConsoleInit();
    vConsolePuts( "\nF64 FreeRTOS boot (emulator; no silicon yet)\n" );
    xTaskCreate( vSupervisorTask, "supervisor", 2048, NULL, 5, NULL );
    vTaskStartScheduler();
    /* Never reached. */
    vConsolePuts( "scheduler returned!\n" );
    f64_halt();
    return 0;
}
