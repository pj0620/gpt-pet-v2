"""Fixtures of the live tier only."""
from __future__ import annotations

import os
import secrets
import shutil
import subprocess
import time
from typing import Any

import httpx
import pytest

from gpt_pet.experiment import free_port

NEO4J_IMAGE = "neo4j:5.26-community"


@pytest.fixture(scope="session")
def neo4j() -> Any:
    """(url, password) of a Neo4j for the memory tests: a throwaway container, removed afterwards,
    so the pet's own memory is never touched. GPTPET_TEST_NEO4J_URL and GPTPET_TEST_NEO4J_PASSWORD
    point at another one."""
    url, password = os.environ.get("GPTPET_TEST_NEO4J_URL"), os.environ.get("GPTPET_TEST_NEO4J_PASSWORD")
    if url and password:
        yield url, password
        return
    if shutil.which("docker") is None:
        pytest.fail("docker is needed for a throwaway Neo4j (or set GPTPET_TEST_NEO4J_URL and GPTPET_TEST_NEO4J_PASSWORD)")
    password = secrets.token_hex(12)
    port = free_port()
    name = f"gptpet-neo4j-test-{os.getpid()}"
    started = subprocess.run(
        ["docker", "run", "--rm", "-d", "--name", name, "-p", f"127.0.0.1:{port}:7474", "-e", f"NEO4J_AUTH=neo4j/{password}",
         "-e", "NEO4J_server_memory_heap_max__size=512m", "-e", "NEO4J_server_memory_pagecache_size=128m", NEO4J_IMAGE],
        capture_output=True,
        text=True,
        check=False,
    )
    if started.returncode != 0:
        pytest.fail(f"could not start a throwaway Neo4j: {started.stderr.strip()[:300]} (is Docker Desktop running?)")
    url = f"http://127.0.0.1:{port}"
    deadline = time.monotonic() + 120
    try:
        while True:
            try:
                response = httpx.post(f"{url}/db/neo4j/query/v2", json={"statement": "RETURN 1"}, auth=("neo4j", password), timeout=5)
                if response.status_code in (200, 202):
                    break
            except httpx.HTTPError:
                pass
            if time.monotonic() > deadline:
                pytest.fail("the throwaway Neo4j did not come up in 120 s")
            time.sleep(1)
        yield url, password
    finally:
        subprocess.run(["docker", "stop", name], capture_output=True, check=False)
