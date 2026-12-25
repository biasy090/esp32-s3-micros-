#include <gtest/gtest.h>

#include <atomic>
#include <thread>
#include <vector>

#include "car_host/ring_buffer.hpp"

using car_host::RingBuffer;

TEST(RingBufferTest, EmptyAndPop)
{
  RingBuffer<int, 4> rb;
  int v = 0;
  EXPECT_TRUE(rb.empty());
  EXPECT_FALSE(rb.full());
  EXPECT_EQ(rb.size(), 0u);
  EXPECT_EQ(rb.capacity(), 4u);
  EXPECT_FALSE(rb.pop(v));
}

TEST(RingBufferTest, PushPopFifo)
{
  RingBuffer<int, 4> rb;
  EXPECT_TRUE(rb.push(10));
  EXPECT_TRUE(rb.push(20));
  EXPECT_TRUE(rb.push(30));
  EXPECT_EQ(rb.size(), 3u);
  EXPECT_FALSE(rb.full());

  int v = 0;
  EXPECT_TRUE(rb.pop(v));
  EXPECT_EQ(v, 10);
  EXPECT_TRUE(rb.pop(v));
  EXPECT_EQ(v, 20);
  EXPECT_TRUE(rb.pop(v));
  EXPECT_EQ(v, 30);
  EXPECT_FALSE(rb.pop(v));
  EXPECT_TRUE(rb.empty());
}

TEST(RingBufferTest, FullRejects)
{
  RingBuffer<int, 4> rb;
  for (int i = 0; i < 4; ++i) {
    EXPECT_TRUE(rb.push(i));
  }
  EXPECT_TRUE(rb.full());
  EXPECT_EQ(rb.size(), 4u);
  EXPECT_FALSE(rb.push(99));
  int v = 0;
  EXPECT_TRUE(rb.pop(v));
  EXPECT_EQ(v, 0);
  EXPECT_TRUE(rb.push(99));
  EXPECT_TRUE(rb.full());
}

TEST(RingBufferTest, WrapAround)
{
  RingBuffer<int, 4> rb;
  int v = 0;
  for (int round = 0; round < 5; ++round) {
    for (int i = 0; i < 4; ++i) {
      EXPECT_TRUE(rb.push(round * 10 + i));
    }
    for (int i = 0; i < 4; ++i) {
      EXPECT_TRUE(rb.pop(v));
      EXPECT_EQ(v, round * 10 + i);
    }
    EXPECT_TRUE(rb.empty());
  }
}

TEST(RingBufferTest, Clear)
{
  RingBuffer<int, 4> rb;
  EXPECT_TRUE(rb.push(1));
  EXPECT_TRUE(rb.push(2));
  EXPECT_TRUE(rb.push(3));
  rb.clear();
  EXPECT_TRUE(rb.empty());
  int v = 0;
  EXPECT_FALSE(rb.pop(v));
  EXPECT_TRUE(rb.push(7));
  EXPECT_TRUE(rb.pop(v));
  EXPECT_EQ(v, 7);
}

TEST(RingBufferTest, SpscThreaded)
{
  RingBuffer<int, 64> rb;
  constexpr int kTotal = 200000;
  int mismatch = 0;
  int consumed = 0;

  std::thread producer([&rb]() {
      for (int i = 0; i < kTotal; ) {
        if (rb.push(i)) {
          ++i;
        } else {
          std::this_thread::yield();
        }
      }
    });
  std::thread consumer([&]() {
      int expected = 0;
      while (consumed < kTotal) {
        int v = 0;
        if (rb.pop(v)) {
          if (v != expected) {
            ++mismatch;
          }
          ++expected;
          ++consumed;
        } else {
          std::this_thread::yield();
        }
      }
    });

  producer.join();
  consumer.join();
  EXPECT_EQ(mismatch, 0);
  EXPECT_EQ(consumed, kTotal);
  EXPECT_TRUE(rb.empty());
}