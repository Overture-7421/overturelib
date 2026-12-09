// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;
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
    CountDownLatch secondRan = new CountDownLatch(1);
    HardwareConfigQueue.enqueue(
        () -> {
          throw new IllegalStateException("simulated CAN write failure");
        });
    HardwareConfigQueue.enqueue(secondRan::countDown);

    assertTrue(secondRan.await(5, TimeUnit.SECONDS));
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
}
