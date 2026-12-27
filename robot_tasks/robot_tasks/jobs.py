"""Jobs, their queue and the checks on a new job. No ROS in here."""
from dataclasses import dataclass, field


@dataclass
class Job:
    id: str
    from_station: int
    to_station: int
    item_class: str
    count: int
    handle: object = None
    passed_over: int = 0
    picked: int = 0
    told: tuple = ()            # last feedback
    failures: list = field(default_factory=list)


def check(from_station, to_station, item_class, count, stations, classes, tool):
    """None if the job is possible, otherwise the reason. to_station is already filled in."""
    for s in (from_station, to_station):
        if s not in stations:
            return f'station {s} does not exist (there are {", ".join(map(str, stations))})'
    if from_station == to_station:
        return f'from and to are both station {from_station}'
    if item_class not in classes:
        return f'unknown item class {item_class!r} (known: {", ".join(classes)})'
    if tool not in classes[item_class]['tools']:
        return f'the {tool} tool cannot pick {item_class}'
    if count < 1:
        return 'count must be at least 1'
    return None


class JobQueue:
    """One queue per station. The next job is the one with the shortest rail travel, unless a job was passed over
    max_passes times already."""

    def __init__(self, stations, max_passes=5):
        self.queues = {s: [] for s in stations}
        self.order, self.max_passes = [], max_passes

    def __len__(self):
        return len(self.order)

    def add(self, job):
        self.queues[job.from_station].append(job)
        self.order.append(job)

    def remove(self, job):
        self.queues[job.from_station].remove(job)
        self.order.remove(job)

    def pop(self, travel):
        """travel: function from station to rail travel in m."""
        if not self.order:
            return None
        starved = [j for j in self.order if j.passed_over >= self.max_passes]
        if starved:
            job = starved[0]
        else:
            heads = [q[0] for q in self.queues.values() if q]
            job = min(heads, key=lambda j: (travel(j.from_station), self.order.index(j)))
        for j in self.order[:self.order.index(job)]:
            j.passed_over += 1
        self.remove(job)
        return job
