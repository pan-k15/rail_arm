"""The HTTP side of the job API, with a stand-in for the picker."""
import pytest


@pytest.fixture(autouse=True)
def needs_fastapi():
    """In here and not at the top: there, colcon would skip every test of the package with it."""
    pytest.importorskip('fastapi')
    pytest.importorskip('uvicorn')


class Stand:
    status, jobs = None, {}

    def submit(self, new):
        self.jobs['abc'] = {'id': 'abc', **new.model_dump()}
        return self.jobs['abc']


def endpoint(app, path, method):
    return next(r.endpoint for r in app.routes if getattr(r, 'path', '') == path and method in r.methods)


def test_routes():
    from fastapi import HTTPException

    from robot_tasks.mission_api import NewJob, make_app
    stand = Stand()
    app = make_app(stand)
    status = endpoint(app, '/rail/status', 'GET')
    with pytest.raises(HTTPException) as e:
        status()
    assert e.value.status_code == 503
    stand.status = {'state': 'IDLE'}
    assert status() == {'state': 'IDLE'}
    made = endpoint(app, '/rail/jobs', 'POST')(NewJob(from_station=1, item_class='pouch'))
    assert made['id'] == 'abc' and made['count'] == 1 and made['to_station'] == 0
    assert endpoint(app, '/rail/jobs/{job_id}', 'GET')('abc') == made
    with pytest.raises(HTTPException) as e:
        endpoint(app, '/rail/jobs/{job_id}', 'GET')('nope')
    assert e.value.status_code == 404


def test_bad_counts_are_refused():
    from pydantic import ValidationError

    from robot_tasks.mission_api import NewJob
    for n in (0, -1, 300):
        with pytest.raises(ValidationError):
            NewJob(from_station=1, item_class='pouch', count=n)
