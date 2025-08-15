# Test and Deploy "delete inactive user" Application 

## Prerequisite

Docker engine installed with docker build and docker compose tools. 

## Step 1 Download keycloak test image

### To run the keycloakd docker image 

'''docker run -p 127.0.0.1:8080:8080 -e KC_BOOTSTRAP_ADMIN_USERNAME=admin -e KC_BOOTSTRAP_ADMIN_PASSWORD=admin quay.io/keycloak/keycloak:26.3.2 start-dev1```

After that, log in to the server using admin:admin. 
Add some user groups, add some users. Add users to some groups.

Need to configure keycloak client access (allowing rest api calls)

## Step 2 Run the application

### Startint the delete inactive user 90 days app using docker compose 

    ```
        # using docker compose to get cotainers up 
        docker compose -f docker/docker-compose.yml up -d 
    ```
### Check the containers, there should two containers
    ```
        # Check docker containers 
        docker ps 
    ```
Two docker containers running 
* docker-keycloak-configured-1          -  keycloak
* docker-keycloak-inactive-user-90-1    - app
  
### Check the logs 
    ```
    docker container logs docker-keycloak-inactive-user-90-1
    ```
After that,  you can see that the logs shows: 
    ```
    xxxxxxxxxxxx INFO delete_inactive_user - main: Sleeping for 24 hr = 86400 s for the next check
    ```


## Deploy on the servers

### Save the docker image for the App

```
    docker save docker-keycloak-inactive-user-90:latest | gzip > docker-keycloak-inactive-user-90:ddmmyyyy.tar.gz
```
Export the application docker image 

### Deploy on the servers
1. Upload image, docker, docker compose file to the server (worker node) to ```/romih_t1/opt/rmf/orio_bridge```
2. Load image inside docker image 
3. Configure the keycloak to add new clinet for delete user. Get the client id and secret inside the configure file. Update realm name etc
4. Run the docker compose 
5. Configure the [HA script](https://hope-amps.atlassian.net/wiki/spaces/SC/pages/76906935/Delete+90+days+inactive+user)  


  





    
    