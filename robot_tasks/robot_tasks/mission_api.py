"""HTTP job API: POST /rail/jobs, GET /rail/jobs/{id}, GET /rail/status. No login, so it listens on localhost only
unless the host parameter says otherwise."""
import json
import threading

import rclpy
import uvicorn
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from robot_interfaces.action import RailPick
from std_msgs.msg import String

from robot_simulation import config
from robot_tasks.jobs import check


class NewJob(BaseModel):
    from_station: int
    to_station: int = 0                     # 0 = default outbound station
    item_class: str
    count: int = Field(1, ge=1, le=255)


class Mission(Node):

    def __init__(self):
        super().__init__('mission_api')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8000).value
        self.cfg, self.classes = config.station(), config.items()['classes']
        self.status, self.jobs = None, {}
        self.create_subscription(String, '/rail/status', self.on_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client = ActionClient(self, RailPick, '/rail_pick')

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_feedback(self, msg):
        job = self.jobs.get(bytes(msg.goal_id.uuid).hex())
        if job and 'message' not in job:
            job.update(state=msg.feedback.state, picked=msg.feedback.picked_so_far)

    def submit(self, new):
        """Runs in a thread of the web server. Returns the job."""
        if self.status is None or not self.client.server_is_ready():
            raise HTTPException(503, 'the picker is not running')
        to = new.to_station or self.cfg['default_outbound_station']
        reason = self.status['fault'] or check(
            new.from_station, to, new.item_class, new.count, list(self.cfg['stations']), self.classes, self.status['tool'])
        if reason:
            raise HTTPException(422, reason)
        answered = threading.Event()
        future = self.client.send_goal_async(RailPick.Goal(
            from_station=new.from_station, to_station=to, item_class=new.item_class, count=new.count), self.on_feedback)
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(5.0):
            raise HTTPException(504, 'the picker did not answer')
        handle = future.result()
        if not handle.accepted:
            raise HTTPException(409, 'the picker rejected the job')
        job = {'id': bytes(handle.goal_id.uuid).hex(), 'from_station': new.from_station, 'to_station': to,
               'item_class': new.item_class, 'count': new.count, 'state': 'QUEUED', 'picked': 0}
        self.jobs[job['id']] = job

        def on_result(f):
            r = f.result().result
            job.update(state='DONE' if r.picked == new.count else 'FAILED', picked=r.picked, message=r.message)
        handle.get_result_async().add_done_callback(on_result)
        return job


def make_app(mission):
    app = FastAPI(title='Rail Arm')

    @app.post('/rail/jobs', status_code=201)
    def new_job(job: NewJob):
        return mission.submit(job)

    @app.get('/rail/jobs/{job_id}')
    def job(job_id: str):
        if job_id not in mission.jobs:
            raise HTTPException(404, 'no such job')
        return mission.jobs[job_id]

    @app.get('/rail/status')
    def status():
        if mission.status is None:
            raise HTTPException(503, 'the picker is not running')
        return mission.status
    return app


def main():
    rclpy.init()
    mission = Mission()
    executor = SingleThreadedExecutor()
    executor.add_node(mission)
    threading.Thread(target=executor.spin, daemon=True).start()
    uvicorn.run(make_app(mission), host=mission.host, port=mission.port, log_level='warning')
