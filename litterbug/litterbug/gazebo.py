from threading import Lock
from typing import List, Tuple, Optional

import rclpy
from gazebo_msgs.srv import DeleteEntity, GetEntityState, GetModelList, SpawnEntity
from rclpy.impl.rcutils_logger import RcutilsLogger as logger

from litterbug.config import LitterbugConfig
from litterbug.items import Item


class Gazebo(Node):
    """
    Gazebo controls our interface to Gazebo and its various
    plugins for interacting and controlling items within
    the simulation.
    """

    def __init__(self, config: LitterbugConfig, logger: Optional[logger] = None):
        service_name = config["gazebo.service_name"]
        super().__init__(service_name)

        self.__spawn_lock = Lock()

        self.__models_directories = config["gazebo.models_directories"]

        self.__spawn_entity_client = self.create_client(
            SpawnEntity, config["gazebo.topics.spawn_entity"]
        )
        self.__delete_entity_client = self.create_client(
            DeleteEntity, config["gazebo.topics.delete_entity"]
        )
        self.__get_model_list_client = self.create_client(
            GetModelList, config["gazebo.topics.get_model_list"]
        )
        self.__get_entity_state_client = self.create_client(
            GetEntityState, config["gazebo.topics.get_entity_state"]
        )

        self.logger: Optional[logger] = self.get_logger()

    def wait_for_ready(self):
        """
        wait_for_ready spins until each client is ready to operate
        """
        self.__spawn_entity_client.wait_for_service()
        self.__delete_entity_client.wait_for_service()
        self.__get_model_list_client.wait_for_service()
        self.__get_entity_state_client.wait_for_service()

    def spawn_item(self, item: Item):
        with self.__spawn_lock:
            if self.item_exists(item):
                if self.logger is not None:
                    self.logger.error(
                        f"Item {item.name} already exists; can not create"
                    )
                raise ItemAlreadyExists(item)

            request = SpawnEntity.Request()
            request.name = item.name
            # TODO - get XML smartly
            # request.xml = open(f"{self.__models_directories[0]}/{item.model}", "r").read()

            x, y, z = item.origin

            request.initial_pose.position.x = x
            request.initial_pose.position.y = y
            request.initial_pose.position.z = z

            x, y, z, w = item.orientation

            request.initial_pose.orientation.x = x
            request.initial_pose.orientation.y = y
            request.initial_pose.orientation.z = z
            request.initial_pose.orientation.w = w

            future = self.__spawn_entity_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            response: SpawnEntity.Response = future.result()

            if not response.success:
                if self.logger is not None:
                    self.logger.error(
                        f"Could not add item {item.name} - {response.status_message}"
                    )
                raise CouldNotAddItem(item, response.status_message)
            if self.logger is not None:
                self.logger.info(f"Added item {item.name}")

    def item_exists(self, item: Item) -> bool:
        """
        item_exists checks if an item exists in the world
        """
        request = GetEntityState.Request()
        request.name = item.name

        future = self.__get_entity_state_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response: GetEntityState.Response = future.result()

        return response.success

    def delete_item(self, item: Item):
        """
        delete_item deletes an item from the world
        """
        if not self.item_exists(item):
            if self.logger is not None:
                self.logger.error(f"Item {item.name} does not exist")
            raise ItemDoesNotExist(item)

        request = DeleteEntity.Request()
        request.name = item.name

        future = self.__delete_entity_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response: DeleteEntity.Response = future.result()

        if not response.success:
            if self.logger is not None:
                self.logger.error(
                    f"Could not delete item {item.name} - {response.status_message}"
                )
            raise CouldNotDeleteItem(item, response.status_message)
        if self.logger is not None:
            self.logger.info(f"Deleted item {item.name}")

    def get_model_list(self) -> List[Item]:
        """
        list_items returns a list of items that exist in the world
        """
        request = GetModelList.Request()
        future = self.__get_model_list_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response: GetModelList.Response = future.result()

        if not response.success:
            if self.logger is not None:
                self.logger.error(f"Could not list models - {response.status_message}")
            raise CouldNotListModels(response.status_message)

        return response.model_names

    def get_model(
        self, model_name: str
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float, float]]:
        """
        get_model returns the position and orientation of a model
        """
        request = GetEntityState.Request()
        request.model_name = model_name

        future = self.__get_model_state_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response: GetEntityState.Response = future.result()

        if not response.success:
            if self.logger is not None:
                self.logger.error(
                    f"Could not get model {model_name} - {response.status_message}"
                )
            raise CouldNotGetModel(model_name, response.status_message)

        return (
            (
                response.pose.position.x,
                response.pose.position.y,
                response.pose.position.z,
            ),
            (
                response.pose.orientation.x,
                response.pose.orientation.y,
                response.pose.orientation.z,
                response.pose.orientation.w,
            ),
        )

    def generate_csv(self, filepath: str):
        """
        generate_csv generates a CSV file of the current world
        """
        items = self.list_items()
        Item.to_csv(items, filepath)


class ItemAlreadyExists(Exception):
    """
    ItemAlreadyExists is an exception that is raised when an item
    is attempted to be added to the gazebo world, but it already
    exists.
    """

    def __init__(self, item: Item):
        self.item = item

    def __str__(self):
        return f"Item {self.item.name} already exists; can not create"


class ItemDoesNotExist(Exception):
    """
    ItemDoesNotExist is an exception that is raised when an item
    is attempted to be removed from the gazebo world, but it does
    not exist.
    """

    def __init__(self, item: Item):
        self.item = item

    def __str__(self):
        return f"Item {self.item.name} does not exist"


class CouldNotAddItem(Exception):
    """
    CouldNotAddItem is an exception that is raised when an item
    is attempted to be added to the gazebo world, but it fails
    for some reason.
    """

    def __init__(self, item: Item, status_message: str):
        self.item = item
        self.status_message = status_message

    def __str__(self):
        return f"Could not add item {self.item.name} - {self.status_message}"


class CouldNotDeleteItem(Exception):
    """
    CouldNotDeleteItem is an exception that is raised when an item
    is attempted to be removed from the gazebo world, but it fails
    for some reason.
    """

    def __init__(self, item: Item, status_message: str):
        self.item = item
        self.status_message = status_message

    def __str__(self):
        return f"Could not delete item {self.item.name} - {self.status_message}"


class CouldNotListModels(Exception):
    """
    CouldNotListModels is an exception that is raised when an item
    is attempted to be listed from the gazebo world, but it fails
    for some reason.
    """

    def __init__(self, status_message: str):
        self.status_message = status_message

    def __str__(self):
        return f"Could not list models - {self.status_message}"


class CouldNotGetModel(Exception):
    """
    CouldNotGetModel is an exception that is raised when an item
    is attempted to be listed from the gazebo world, but it fails
    for some reason.
    """

    def __init__(self, model_name: str, status_message: str):
        self.model_name = model_name
        self.status_message = status_message

    def __str__(self):
        return f"Could not get model {self.model_name} - {self.status_message}"
