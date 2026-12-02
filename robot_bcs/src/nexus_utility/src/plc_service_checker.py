#!/usr/bin/env python3

#Ignoring a warning thrown by OpenSSL module to keep the code output cleaner (only on v35)
import warnings 
warnings.filterwarnings(action='ignore',module='.*OpenSSL.*') 

import requests
import sys
import time
import os

ENDPOINT_NAME: str = "local"

def request_api(request, url):
    r = requests.get(url = url, headers = PARAMETERS)
    if not r.ok:
         print("Can't access {} list").format(request)
         sys.exit(1)
         
    return r.json()

if __name__ == "__main__":
    id = -1

    time.sleep(1)

    endpoints_URL = "http://85.85.85.10:9000/api/endpoints"
    KEY = os.getenv('KEY')
    PARAMETERS = {"X-API-Key":KEY}
                
    endpoints = request_api("endpoints", endpoints_URL)

    for endpoint in endpoints:
        if endpoint['Name'] == ENDPOINT_NAME:
            id = endpoint['Id']
            break

    if id == -1 :
        print("Couldn't access computer endpoint id")
        sys.exit(1)

    containers_URL = "http://85.85.85.10:9000/api/endpoints/{}/docker/containers/json".format(id)

    containers = request_api("container", containers_URL)

    for container in containers :
        if 'plc' in container['Names'][0] and container['State'] == 'running':
            print('PLC service is running')
            sys.exit(0)
            
    print('PLC service is not running')
    sys.exit(1)

