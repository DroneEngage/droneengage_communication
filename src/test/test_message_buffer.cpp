/**
 * CMessageBuffer counter tests (TASK-07 A1).
 *
 * m_message_count was never incremented in enqueue() while dequeue()
 * and peek_and_pop() decremented it, so the counter underflowed
 * (0 -> 4294967295). size() now exposes it: enqueue 3 -> 3, dequeue 1
 * -> 2, peek_and_pop on empty leaves the count untouched.
 */

#include <cstdio>
#include <memory>

#include "../de_broker/andruav_message_buffer.hpp"

static int g_checks = 0;
static int g_fails = 0;

static void check(bool cond, const char *name)
{
    ++g_checks;
    if (cond) { std::printf("PASS %s\n", name); }
    else      { std::printf("FAIL %s\n", name); ++g_fails; }
}

static std::unique_ptr<MessageWithSocket> makeMsg()
{
    auto m = std::make_unique<MessageWithSocket>();
    m->message = "x";
    m->transport = TRANSPORT_TYPE::UDP;
    return m;
}

int main()
{
    std::printf("=== CMessageBuffer counter tests (TASK-07) ===\n");

    de::comm::CMessageBuffer buf;
    check(buf.size() == 0, "empty buffer size 0");

    buf.enqueue(makeMsg());
    buf.enqueue(makeMsg());
    buf.enqueue(makeMsg());
    check(buf.size() == 3, "enqueue x3 -> size 3");

    auto m1 = buf.dequeue();
    check(m1 != nullptr, "dequeue returns a message");
    check(buf.size() == 2, "dequeue -> size 2");

    auto m2 = buf.peek_and_pop();
    check(m2 != nullptr, "peek_and_pop returns a message");
    check(buf.size() == 1, "peek_and_pop -> size 1");

    auto m3 = buf.dequeue();
    check(m3 != nullptr, "dequeue drains last");
    check(buf.size() == 0, "drained -> size 0");

    check(buf.peek_and_pop() == nullptr, "peek_and_pop on empty -> nullptr");
    check(buf.size() == 0, "empty peek leaves count at 0");

    std::printf("%d checks, %d failures\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
