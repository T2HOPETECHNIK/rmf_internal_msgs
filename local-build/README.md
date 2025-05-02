
## Instructions to build the docker image locally
use the `temp/staging/local-build` branch
### build rosdep-builder and rmf image using:
```
cd ~/SNW-CGH/rmf
docker build -t builder-rosdep:latest -f builder-rosdep.Dockerfile .
mkdir rmf-src && vcs import rmf-src < rmf.repos
#### Temp fix for the fleet adpater for the websocket issues 
cp source/TaskManager.cpp rmf-src/rmf/rmf_ros2/rmf_fleet_adapter/src/rmf_fleet_adapter/TaskManager.cpp
#### Fix the the trajectory visualizer issue 
cp source/visualization.launch.xml rmf-src/rmf/rmf_visualization/rmf_visualization/launch/visualization.launch.xml
docker build --no-cache=true -t rmf:latest -f rmf.Dockerfile .
```
### build rmf-site image using:
```
cd ~/SNW-CGH/rmf-site
mkdir -p rmf-site-src && vcs import rmf-site-src < rmf-site.repos
cp source/read_only_config.yaml rmf-site-src/cgh/cgh/config/cgh/read_only_config.yaml
docker build --no-cache=true -t rmf-site:latest -f cgh.Dockerfile .

```
### Tag and save docker image if needed using:
```
docker tag rmf-site:latest rmf-site:$new_tag # usually the  commit hash from cgh/deploy branch
docker save -o rmf-site.tar rmf-site:$new_tag # saves the tar file in the current folder
# docker save rmf-site:$new_tag | gzip > rmf-site.tar.gz # alternatively, save the image as a .tar.gz
```

### build builder-rmf-web image using:
```
cd ~/SNW-CGH/rmf-web
mkdir rmf-src && vcs import rmf-src < ~/SNW-CGH/rmf/rmf.repos
```
Clone snw-rmf-web into rmf-web-src and rename as rmf-web
Update the resources like images and logos under /rmf-web/dashboard_resources and task definition ids if needed
```
mkdir rmf-web-src && cd rmf-web-src
cd rmf-web-src
git clone git@github.com:T2HOPETECHNIK/snw-rmf-web.git # checkout the branch that the image needs to be built
git checkout $branch_name
mv snw-rmf-web rmf-web
docker build --no-cache=true -t builder-rmf-web:$commit_hash -f builder-rmf-web.Dockerfile .
```

### build rmf-web-dashboard image using:

Update the following according to your setup:
- builder-rmf-web tag
- domain url
- keycloak config if needed

```
docker build --no-cache=true -t rmf-web-dashboard:$Date -f rmf-web-dashboard.Dockerfile .
```

### build rmf-web-rmf-server image using:

update the builder-rmf-web tag if you have tagged differently other than latest

```
docker build --no-cache=true -t rmf-web-rmf-server:$commit_hash -f rmf-web-rmf-server.Dockerfile .
```

### build  smart cart api server image using:

```
cd ~/SNW-CGH/rmf-web
git clone git@github.com:T2HOPETECHNIK/snw-scas.git # user brandon-addKeycloakconfig
docker build --no-cache=true -t rmf-web-scas:$commit_hash -f scas.Dockerfile .
```
