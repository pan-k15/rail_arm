"""Order of the jobs and checks on new jobs."""
from robot_tasks.jobs import Job, JobQueue, check

STATIONS = [1, 2, 3, 4]
CLASSES = {'box': {'tools': ['vacuum', 'gripper']}, 'bottle': {'tools': ['gripper']}}


def job(name, station):
    return Job(name, station, station % 4 + 1, 'box', 1)


def travel_from(here):
    return lambda s: abs(s - here)


def test_shortest_travel_first_and_first_come_within_a_station():
    q = JobQueue(STATIONS)
    for j in (job('a', 4), job('b', 2), job('c', 2), job('d', 1)):
        q.add(j)
    assert [q.pop(travel_from(2)).id for _ in range(4)] == ['b', 'c', 'd', 'a']
    assert q.pop(travel_from(2)) is None and len(q) == 0


def test_equal_travel_goes_to_the_older_job():
    q = JobQueue(STATIONS)
    q.add(job('old', 3))
    q.add(job('new', 1))
    assert q.pop(travel_from(2)).id == 'old'


def test_no_job_is_passed_over_more_than_five_times():
    q = JobQueue(STATIONS, 5)
    q.add(job('far', 4))
    order = []
    for i in range(10):             # near jobs keep coming
        q.add(job(f'near{i}', 1))
        order.append(q.pop(travel_from(1)).id)
    assert order.index('far') == 5


def test_younger_jobs_do_not_count_as_passed_over():
    q = JobQueue(STATIONS)
    q.add(job('a', 1))
    q.add(job('b', 4))
    q.pop(travel_from(1))
    assert q.queues[4][0].passed_over == 0


def test_checks():
    def reason(a, b, item='box', n=1, tool='vacuum'):
        return check(a, b, item, n, STATIONS, CLASSES, tool)
    assert reason(1, 2) is None
    assert 'both station 2' in reason(2, 2)
    assert 'station 7 does not exist' in reason(7, 2)
    assert 'station 0 does not exist' in reason(0, 2)
    assert 'vacuum tool cannot pick bottle' in reason(1, 2, 'bottle')
    assert reason(1, 2, 'bottle', tool='gripper') is None
    assert 'unknown item class' in reason(1, 2, 'brick')
    assert 'count' in reason(1, 2, n=0)
