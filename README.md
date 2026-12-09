# LSA-reference-design-docs

Repository to store mkdocs based documentation for the low-speed shuttle reference design of Autoware. Its first reference design is the campus shuttle.

The guideline follows the six sections of the [reference design template](https://autowarefoundation.github.io/autoware-documentation/main/reference-design/template/): purpose, operating domain, platform, software, integration, and evaluation.

The pages moved to these sections from their old addresses. `hooks/redirects.py` writes a redirect page at each old address. If you move a page, add its old address there.

You can access the document at [https://autowarefoundation.github.io/LSA-reference-design-docs/main/](https://autowarefoundation.github.io/LSA-reference-design-docs/main/)

## Test the document on localhost

* Prepare mkdocs container

```shell
make prepare
```

* Start mkdocs server on the built container

```shell
make serve
```

* You can access the local document on [http://127.0.0.1:8000/LSA-reference-design-docs/](http://127.0.0.1:8000/LSA-reference-design-docs/)

* Build static mkdocs documents

```shell
make build
```
