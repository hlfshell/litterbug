from __future__ import annotations
from abc import ABC, abstractmethod
from uuid import uuid4

from typing import Any, Dict, List, Optional, Tuple


class Item(ABC):
    """
    An item is a generic tracker of position, state,
    model, and anything else that litterbug may need
    for its simulation. It will also manage the host
    of interactions or resulting attributes that an
    item might have as a result.
    """

    def __init__(
        self,
        id: Optional[str],
        origin: Tuple[float, float],
        orientation: Tuple[float, float, float],
        label: str,
        model_path: str,
    ):
        """
        Item is instantiated with an id, label, model,
        origin, and orientation. The id is populated as
        a uuid4 if not provided. The id is considered an
        internal identifier and should not be used for
        external purposes that aren't directly related to
        litterbug.

        The label is linked to the object category;
        essentially, what a computer vision model would
        label the object.

        The origin is the absolute x, y, z position of the
        item in the world, in meters (global coordinates).

        The orientation is the Euler angles of the item.

        The model_path is the path to the model file that
        Gazebo will need to render the item.
        """

        super().__init__()

        if id is None or id == "":
            id = str(uuid4())
        self.id = id
        self.origin = origin
        self.orientation = orientation
        self.label = label
        self.model_path = model_path

    @staticmethod
    def from_csv(
        filepath: str,
    ) -> List[Item]:
        items = []
        with open(filepath) as f:
            for line in f.readlines():
                name, label, model, x, y, z, qx, qy, qz, qw, spawn = line.split(",")

                items.append(
                    Item(
                        name=name,
                        label=label,
                        model=model,
                        origin=(float(x), float(y), float(z)),
                        orientation=(float(qx), float(qy), float(qz), float(qw)),
                        spawn=spawn.strip() == "TRUE",
                    )
                )
        return items

    @staticmethod
    def to_csv(items: List[Item], filepath: str):
        with open(filepath, "w") as f:
            for item in items:
                f.write(
                    f"{item.name},"
                    + f"{item.label},"
                    + f"{item.model},"
                    + f"{item.origin[0]},"
                    + f"{item.origin[1]},"
                    + f"{item.origin[2]},"
                    + f"{item.orientation[0]},"
                    + f"{item.orientation[1]},"
                    + f"{item.orientation[2]},"
                    + f"{item.orientation[3]},"
                    + f"{'TRUE' if item.spawn else 'FALSE'}\n"
                    + "\n"
                )

    @abstractmethod
    def interact(self, message: InteractionRequest):
        """
        interact is an abstract method to be implemented
        by the child class. The goal is to allow a generic
        interface. If the interaction is not valid, or no
        such interaction is utilized for the item, it is
        expected to throw an InvalidInteractionException
        """
        raise InvalidInteractionException(self, message)


class InteractionRequest:
    """
    Interaction Requests are a generic method of passing
    a set action and whatever key/values are necessary
    to execute that action to a given interaction type.
    """

    def __init__(
        self,
        action: str,
        properties: Dict[str, Any],
    ):
        super().__init__()

        self.action = action
        self.properties = properties


class InteractionResponse:
    """
    Interaction Responses are a generic method of passing
    a set of information back to the calling messenger of
    what happened as a result of the interaction. This is
    useful for interactions that don't just change state,
    but are inquisitive in nature; ie returning an
    inventory of an opened object.

    info is an Any type and will be converted to string
    in the broadcast. If you want to pass a complex object
    and the primary consumer is *not* a text model, you
    may need to do additional work for a serialization /
    parser setup. If info is None then it is assumed there
    is no additional information and simply not report it.
    """

    def __init__(
        self,
        action: str,
        success: bool,
        info: Any,
    ):
        super().__init__()

        self.action = action
        self.info = info

    def __str__(self):
        if self.info is None:
            return ""
        return str(self.info)


class InvalidInteractionException(Exception):
    """
    InvalidInteractionException is raised when an interaction
    is attempted on an item that does not have a defined
    interaction
    """

    def __init__(
        self, item: Item, message: InteractionRequest, additional_message: Optional[str]
    ):
        msg = f"Invalid interaction {message.action} for {item.label}"
        if additional_message is not None:
            msg += f" | {additional_message}"
        super().__init__(msg)


class Openable(Item):
    def __init__(
        self,
        id: Optional[str],
        origin: Tuple[float, float],
        orientation: Tuple[float, float, float],
        label: str,
        model_path: str,
        interactions: List[str] = [],
        open: bool = False,
        inventory: Dict[str, List[Item]] = {},
    ):
        super().__init__(id, origin, orientation, label, model_path, interactions)

        self.open = open
        self.inventory = inventory

    def interact(self, message: InteractionRequest) -> InteractionResponse:
        valid_actions = ["open", "close", "take", "put"]
        if message.action not in valid_actions:
            raise InvalidInteractionException(
                self, message, f"Message not one of {valid_actions}"
            )

        if message.action == "open":
            self.open = True
            return InteractionResponse(
                action="open",
                success=True,
                info=None,
            )
        elif message.action == "close":
            self.open = False
            return InteractionResponse(
                action="close",
                success=True,
                info=None,
            )
        elif message.action == "take":
            if not self.open:
                raise InvalidInteractionException(
                    self, message, "Cannot take from a closed object"
                )
            if "item" not in message.properties:
                raise InvalidInteractionException(
                    self, message, "No item specified to take"
                )

        else:
            # Should be unreachable
            raise InvalidInteractionException(self, message)
