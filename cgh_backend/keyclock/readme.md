# Test and Deploy "delete inactive user" Application 

## Prerequisite

Docker engine installed with docker build and docker compose tools. 

## Step 1 Download keycloak test image

Download [keycloak sample image(13.0.1)](https://htlinksg.sharepoint.com/:u:/s/T2PV00104-SNW2-CGH/EWZXN05_KQhHhy7d9b7R4r4BPAvGudWsRBVAa5eaZMix1A?e=3UBq8y) from company hard drive. The file name is: keyloack_inactive_user.tar. It will be used as the sample keycloak server to test the application

    ```
    # load the image inside docker  
    docker load -i keyloack_inactive_user.tar.tar.gz 
    ```
The default user name is admin, default password is admin 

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


  





    
    