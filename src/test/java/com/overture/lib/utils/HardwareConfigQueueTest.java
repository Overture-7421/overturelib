// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class HardwareConfigQueueTest {
  @BeforeEach
  void setUp() {
    HAL.initialize(500, 0);
    HardwareConfigQueue.resetExecutor();
  }

  @AfterEach
  void tearDown() {
    HardwareConfigQueue.resetExecutor();
    HardwareConfigQueue.shutdown();
  }

  @Test
  void defaultWorkerSerializesTasksInFifoOrderOnNamedDaemonThread() throws InterruptedException {
    List<Integer> order = Collections.synchronizedList(new ArrayList<>());
    AtomicReference<String> workerThreadName = new AtomicReference<>();
    CountDownLatch done = new CountDownLatch(3);

    for (int i = 0; i < 3; i++) {
      final int idx = i;
      HardwareConfigQueue.enqueue(
          () -> {
            workerThreadName.set(Thread.currentThread().getName());
            order.add(idx);
            done.countDown();
          });
    }

    assertTrue(done.await(5, TimeUnit.SECONDS));
    assertEquals(List.of(0, 1, 2), order);
    assertEquals("OvertureHardwareConfig", workerThreadName.get());
  }

  @Test
  void throwingTaskDoesNotKillSharedWorkerForSubsequentTasks() throws InterruptedException {
    AtomicReference<Thread> beforeThread = new AtomicReference<>();
    AtomicReference<Thread> afterThread = new AtomicReference<>();
    CountDownLatch secondRan = new CountDownLatch(1);
    HardwareConfigQueue.enqueue(() -> beforeThread.set(Thread.currentThread()));
    HardwareConfigQueue.enqueue(
        () -> {
          throw new IllegalStateException("simulated CAN write failure");
        });
    HardwareConfigQueue.enqueue(
        () -> {
          afterThread.set(Thread.currentThread());
          secondRan.countDown();
        });

    assertTrue(secondRan.await(5, TimeUnit.SECONDS));
    assertSame(beforeThread.get(), afterThread.get());
  }

  @Test
  void synchronousTestExecutorIsolatesUncheckedExceptions() {
    HardwareConfigQueue.setExecutorForTesting(Runnable::run);
    assertDoesNotThrow(
        () ->
            HardwareConfigQueue.enqueue(
                () -> {
                  throw new IllegalStateException("simulated sync failure");
                }));
  }

  @Test
  void concurrentEnqueueAndShutdownNeverThrowsRejectedExecution() throws InterruptedException {
    AtomicReference<Throwable> failure = new AtomicReference<>();
    Thread shutter =
        new Thread(
            () -> {
              for (int i = 0; i < 100; i++) {
                HardwareConfigQueue.shutdown();
              }
            });
    Thread enqueuer =
        new Thread(
            () -> {
              try {
                for (int i = 0; i < 200; i++) {
                  HardwareConfigQueue.enqueue(() -> {});
                }
              } catch (Throwable t) {
                failure.set(t);
              }
            });
    shutter.start();
    enqueuer.start();
    shutter.join(5000);
    enqueuer.join(5000);
    assertEquals(null, failure.get());
  }

  @Test
  void testExecutorSeamRunsTasksSynchronouslyOnCallingThread() {
    List<String> executed = new ArrayList<>();
    Thread callingThread = Thread.currentThread();
    AtomicReference<Thread> taskThread = new AtomicReference<>();

    HardwareConfigQueue.setExecutorForTesting(Runnable::run);
    HardwareConfigQueue.enqueue(
        () -> {
          taskThread.set(Thread.currentThread());
          executed.add("config-write");
        });

    assertEquals(List.of("config-write"), executed);
    assertEquals(callingThread, taskThread.get());
  }

  @Test
  void enqueueNeutralModeUsesInjectedTestExecutor() {
    List<String> executed = new ArrayList<>();
    HardwareConfigQueue.setExecutorForTesting(Runnable::run);
    HardwareConfigQueue.enqueueNeutralMode(true, () -> executed.add("neutral-coast"));
    HardwareConfigQueue.enqueueNeutralMode(false, () -> executed.add("neutral-brake"));
    assertEquals(List.of("neutral-coast", "neutral-brake"), executed);
  }

  @Test
  void awaitIdleWaitsForInFlightBackgroundTask() {
    List<String> executed = Collections.synchronizedList(new ArrayList<>());
    HardwareConfigQueue.enqueue(
        () -> {
          try {
            Thread.sleep(30);
          } catch (InterruptedException ex) {
            Thread.currentThread().interrupt();
          }
          executed.add("finished");
        });

    assertTrue(HardwareConfigQueue.awaitIdle(2000));
    assertEquals(List.of("finished"), executed);
  }
}
