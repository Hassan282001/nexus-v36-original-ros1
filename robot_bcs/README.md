# Description
This repository covers the codebase that runs on the robot BCS and RCS computers.  It is mainly based on ROS 1 stack.  Docker Images are available as DevOps tools to support compilation, tests, builds and deployments.  To ensure consistent and reproducible results, this repository makes use of `docker-compose`.  Ensure you have a recent version.
```sh
docker-compose --version
docker-compose version 1.29.1, build c34c88b2
```
To install `docker-compose`, refer to https://docs.docker.com/compose/install/.
# Usage
```sh
# Set Nexus Docker Registry URL Environment Variable (~/.bashrc, ~/.zshrc)
export NEXUS_REGISTRY_URL=registry.digitalocean.com/nexus-robotics

# Login to Nexus Docker Registry (required once)
export NEXUS_REGISTRY_TOKEN=<token>
docker login registry.digitalocean.com

# Compile
docker-compose run compile

# Clean
docker-compose run clean

# Analyze
export SONAR_TOKEN=<bcs_sonar_token>; docker-compose run analyze

# Run Tests
export BCS_TAG=<image_tag>; docker-compose -f docker-compose-tests.yml up
(e.g. export BCS_TAG=latest; docker-compose -f docker-compose-tests.yml up)

# Build Docker Image (must be done after compile)
export BCS_TAG=<image_tag>; docker-compose build
(e.g. export BCS_TAG=latest; docker-compose build)

# Push Image to Registry
export BCS_TAG=<image_tag>; docker-compose push
(e.g. export BCS_TAG=latest; docker-compose push)

# Run BCS Container
export BCS_TAG=<image_tag>; docker-compose run bcs
(e.g. export BCS_TAG=latest; docker-compose run bcs)

# Run RCS Container
export BCS_TAG=<image_tag>; docker-compose run rcs
(e.g. export BCS_TAG=latest; docker-compose run rcs)
```

# Notes
1) The default folder of the docker image is `/app`.  This folder contains the official compiled version of the `BCS` stack.
2) When you launch `docker-compose run bcs`, the `/work` container folder is mounted and linked to your local `BCS` root folder.  Inside the container, you could source `/work/devel/setup.bash`, to make use of that development version.
3) To compile `BCS` repository, you could run `docker-compose run compile` from the host or run `catkin_make` from the container.  These two options are identical.  The compiled artifacts will end up into your host `BCS` repository root directory.
4) To edit files, you have two options.  You could edit files from your host directly.  This approach is better to make use of IDE if available.  But you could use simple `nano` or `vim` editors inside the container.  However you'll need to install them as the image does not contain such extra tools.
5) You must perform `docker-compose run compile` before `docker-compose build`.

# How to Run the Pipeline for a New Tag
1) Make sure you are on develop and are checked out on the commit you want the tag for. Usually the latest commit on develop
2) `git tag <tag>`
3) `git push --tags`
